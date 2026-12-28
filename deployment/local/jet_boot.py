"""Manual, idempotent JetRover session startup. No motion or boot changes."""
import fcntl
import hashlib
import shutil
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import tempfile
import time
from urllib.request import urlopen

from .phase1_supervised import (CONFIG_FILE, ENHANCED, ENHANCED_HASHES,
                                STOCK, TOPIC, BUS, owner, require)
from .phase15_suite import controller
from .phase15_feedback import Stream, RAW, STATE, STATUS

FACTORY = "start_app_node.service"
DATA = Path.home() / "zsy_projects/data/experiments"
IDS = DATA / "dual_camera_20261211/camera_identities.json"
DEVICE = Path("/dev/rrc")
SUDO = ["sudo", "-n"]
PY = "/usr/bin/python3"


def holders(device):
    require(device.is_char_device(), f"设备缺失 {device}")
    result = sp.run(SUDO + ["fuser", str(device)], capture_output=True, text=True, timeout=5)
    if result.returncode == 1 and not result.stdout.strip() and not result.stderr.strip():
        return []
    require(result.returncode == 0 and result.stdout.strip(), f"无法确定占用 {device}")
    return result.stdout.split()


def process(pid):
    return (Path("/proc") / pid / "cmdline").read_bytes().decode().strip("\0").split("\0")


def procs():
    for path in Path("/proc").glob("[0-9]*"):
        try:
            yield path.name, process(path.name)
        except (FileNotFoundError, ProcessLookupError, PermissionError, UnicodeDecodeError):
            continue


def factory_state():
    return sp.check_output(["systemctl", "show", "-p", "ActiveState", "--value",
                            FACTORY], text=True, timeout=5).strip()


def mode():
    state = factory_state()
    pids = holders(DEVICE)
    require(len(pids) <= 1, f"串口多重占用 {pids}")
    if state == "active":
        require(len(pids) == 1, "原厂启动尚未完成，请稍后检查")
        pid = pids[0]
        path = STOCK / "lib/ros_robot_controller/ros_robot_controller"
        require(str(path) in process(pid) and
                (Path("/proc") / pid / "cgroup").read_text().strip().endswith("/"+FACTORY),
                "串口持有者与原厂服务不符")
        return "factory"
    require(state == "inactive", f"原厂服务状态 {state}")
    if pids:
        require(owner()[3].startswith("idc-vendor-feedback-full-"), "非增强驱动")
        return "enhanced"
    units = sp.check_output(["systemctl","list-units","--no-legend","--plain",
                             "idc-vendor-feedback-full-*.service"],text=True,timeout=5)
    require(not units.strip(), "增强驱动单元已存在，尚未取得串口，禁止重复启动")
    require(not any(any(x.endswith("/ros_robot_controller/ros_robot_controller")
                        for x in args[:2]) for _, args in procs()), "发现未持有串口的驱动")
    return "free"


def launch(name, args, extra=None):
    env = {k: os.environ[k] for k in (
        "PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH",
        "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "ROS_DISTRO", "ROS_VERSION", "ROS_PYTHON_VERSION",
        "MACHINE_TYPE", "RMW_IMPLEMENTATION", "CYCLONEDDS_URI") if k in os.environ}
    env.update(extra or {})
    if args[0] == "ros2":
        args = [shutil.which("ros2"), *args[1:]]
    unit = name + str(time.time_ns())
    print("启动", unit, flush=True)
    sp.run(SUDO + ["systemd-run", "--collect", "--unit="+unit, "--uid=ubuntu",
                   "--property=Restart=no", "--working-directory="+os.getcwd()] +
           [f"--setenv={k}={v}" for k,v in env.items()] + args, check=True, timeout=20)

def wait_for(check, seconds=25):
    deadline = time.monotonic() + seconds
    while True:
        try:
            return check()
        except (OSError, ValueError, KeyError, TypeError) as exc:
            if time.monotonic() >= deadline:
                raise RuntimeError(str(exc)) from exc
            time.sleep(.5)


def preflight():
    from ros_robot_controller import ros_robot_controller_node
    from ament_index_python.packages import get_package_prefix
    import cv2, rclpy, pydantic
    root = Path(ros_robot_controller_node.__file__).resolve().parent
    require(ENHANCED in root.parents and all(
        hashlib.sha256((root/name).read_bytes()).hexdigest() == digest
        for name,digest in ENHANCED_HASHES.items()), "1208 overlay 或驱动哈希不匹配")
    require(shutil.which("ros2") == "/opt/ros/humble/bin/ros2", "ROS2 入口异常")
    require(CONFIG_FILE.is_file() and IDS.is_file(), "缺厂商配置或双相机身份")
    json.loads(IDS.read_text())
    require(get_package_prefix('ros_robot_controller') == str(ENHANCED), "驱动入口错误")
    for pkg in ('servo_controller','d405_bringup','environment_camera_bringup'):
        get_package_prefix(pkg)
    require(pydantic.VERSION.startswith("2."), "需要 pydantic 2")
    if Path('.git').exists():
        print("HEAD", sp.check_output(["git","rev-parse","--short","HEAD"],text=True).strip())
    else:
        print("deployed jet_boot sha256",hashlib.sha256(Path(__file__).read_bytes()).hexdigest())


def driver(start):
    current = mode()
    print("RRC", current, flush=True)
    if current != "enhanced":
        require(start, "未切换。现场确认静止和净空后运行 ~/jet start")
        if current == "factory":
            print("停止原厂整车服务，等待串口释放", flush=True)
            sp.run(SUDO + ["systemctl","stop",FACTORY], check=True, timeout=130)
        require(mode() == "free", "串口未释放")
        launch("idc-vendor-feedback-full-p15-", ["ros2","run","ros_robot_controller",
               "ros_robot_controller"], {"IDC_VENDOR_FEEDBACK_ENABLED":"1",
               "IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL":"0","IDC_VENDOR_FEEDBACK_HZ":"10",
               "IDC_VENDOR_FEEDBACK_TIMEOUT_S":"0.1"})
        wait_for(lambda: require(len(holders(DEVICE)) == 1, "增强驱动尚未取得串口"))
        owner()
    print("1208 PID",owner()[0])


def verify_graph(node, with_servo):
    expected = {TOPIC:[], "/joint_controller":[], BUS+"set_state":[],
                BUS+"set_position":["servo_manager"] if with_servo else [],
                "/ros_robot_controller/set_motor":[], RAW:["ros_robot_controller"],
                STATE:["ros_robot_controller"], STATUS:["ros_robot_controller"]}
    for topic,names in expected.items():
        pubs = [p.node_name for p in node.get_publishers_info_by_topic(topic)]
        require(pubs == names, f"发布者不符 {topic} {pubs}")
    for topic,name in [(BUS+"set_position","ros_robot_controller"),
                       (BUS+"set_state","ros_robot_controller"),
                       (TOPIC,"controller_manager" if with_servo else None)]:
        subs = [s.node_name for s in node.get_subscriptions_info_by_topic(topic)]
        require(subs.count(name)==1 if name else not subs, f"订阅者不符 {topic} {subs}")


def controls(node, start):
    exists = any(any(a.endswith('/servo_controller/lib/servo_controller/servo_controller')
                     for a in args[:2]) for _,args in procs())
    if not exists:
        require(start, "ServoManager 缺失")
        wait_for(lambda: verify_graph(node,False))
        launch("idc-p15-servo-", ["ros2","run","servo_controller","servo_controller",
               "--ros-args","--params-file",str(CONFIG_FILE),"-p","base_frame:=base_link"])
    wait_for(lambda: verify_graph(node,True))
    print("ServoManager PID",controller()[0])
    stream = Stream(node)
    try:
        row = stream.next(timeout=5)
        for _ in range(9):
            row = stream.next()
        print("六路真实反馈 10/10", list(map(int,row[3:])), flush=True)
    finally:
        stream.close()

def cameras(node, start):
    import socket
    devices = [("/d405/wrist/color/image_rect_raw","d405_bringup","d405.launch.py",
                "realsense2_camera_node","8086:0b5b"),
               ("/environment/rgb/image_raw","environment_camera_bringup","environment.launch.py",
                "camera_container","2bc5:0559")]
    for topic,pkg,file,marker,usb in devices:
        if node.count_publishers(topic)==0:
            require(start, f"无相机发布 {topic}")
            require(not any(marker in " ".join(args) or file in args for _,args in procs()),
                    f"{pkg} 已有进程但未发现图像，检查日志")
            sp.run(["lsusb","-d",usb],check=True,stdout=sp.DEVNULL,timeout=5)
            launch("idc-jet-camera-",["ros2","launch",pkg,file])
        wait_for(lambda: require(node.count_publishers(topic)==1,f"相机发布数量异常 {topic}"))
    folder = None
    for port in (8765,8767):
        with socket.socket() as probe:
            if probe.connect_ex(("127.0.0.1",port)) == 0:
                continue
        require(start,f"预览未启动 {port}")
        if folder is None:
            folder = Path(tempfile.mkdtemp(prefix="jet_",dir=DATA))
            print("记录目录",folder)
        args = ([PY,"deployment/local/stage1_inspection.py","--output",str(folder/"dual"),
                 "--seconds","0","--camera-id","wrist_rgb","--environment-camera-topic",
                 devices[1][0],"--camera-pairing-basis","host_receive_diagnostic",
                 "--camera-identities",str(IDS),"--sensor-record-hz","0.2","--preview-port","8765"]
                if port==8765 else [PY,"-u","-m","deployment.local.phase16_live",
                 str(folder/"measure"),"--seconds","3600","--port","8767","--dynamic",
                 "--layout","pilot","--g4","--roi-offset","-26","44"])
        launch(f"idc-jet-{port}-",args)
    def frames():
        def get(port):
            with urlopen(f"http://127.0.0.1:{port}/status.json",timeout=2) as r:
                return json.load(r)
        dual = get(8765)
        require(all(0<=dual[k+"_age_s"]<.5 for k in ("wrist","environment")), "双图过期")
        s = get(8767)
        require(all(0<=time.monotonic_ns()-t<500000000 for t in
                    [s["frame"]["t"],s["pulse"][2]]), "视觉或反馈过期")
        return s
    a = wait_for(frames)
    time.sleep(.55)
    b = wait_for(frames)
    require(b["count"]>a["count"] and b["pulse"][0]>a["pulse"][0],"帧号或反馈未更新")
    print("8765 双图正常 · 8767 帧",b["count"],
          "· 外壳", "有深度" if (b["frame"]["point"] or {}).get("xyz") else "需重定位",
          "· 棋盘", "已检测" if 0<=b["now"]-b.get("grid_t",0)<1e9 and b.get("grid") else "未检测")
    grid = b.get("grid") or {}
    if grid.get("rms_px",99) >= .5 or abs(grid.get("pitch_mm",0)-24) >= 1:
        print("棋盘质量未通过，检查遮挡及平整度")
    if b["now"]-b["begin"]>=b["seconds"]*1e9:
        print("8767 已结束录制，仅预览")


def main(start,pose="NONE"):
    import rclpy
    with (DATA/".jet.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        preflight()
        driver(start)
        rclpy.init()
        node = rclpy.create_node("jet_boot_check")
        try:
            time.sleep(3)
            controls(node,start)
            cameras(node,start)
            owner()
            verify_graph(node,True)
            print("READY · 观测就绪",flush=True)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        # Explicit CLI startup only. Unit restarts and status never call this step.
        if start and pose!="NONE":
            from deployment.local.jet_manual import run
            run(pose)


if __name__=="__main__":
    try:
        args=sys.argv[1:]
        pose="NONE"
        if args and args[0]=="start":
            from deployment.local.jet_manual import CONFIG, POSES
            require(len(args)==1 or (len(args)==3 and args[1]=="--pose"),"start [--pose B|factory|none]")
            pose=(args[2] if len(args)==3 else CONFIG["startup"]).upper()
            require(pose in POSES or pose=="NONE","unknown pose")
            require(pose=="NONE" or sys.stdin.isatty(),"pose startup requires an attended terminal")
            print("Project startup pose",pose,flush=True)
        else:
            require(args==["status"],"expected status or start")
        main(args[0]=="start",pose)
    except Exception as exc:
        sys.exit(f"NOT READY · {type(exc).__name__}: {exc}")
