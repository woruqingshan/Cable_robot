# Agent working rules

- New development sessions first read docs/PROJECT_CONTEXT.md, docs/DEVELOPMENT_STATUS.md and docs/DEVELOPMENT_ENVIRONMENT.md, then task-specific documentation and actual source. Do not repeat a complete recovery within the same session.
- Reuse existing drivers, protocols, data interfaces, scripts, IK and ROS nodes. Before implementing, actively find existing similar work and trace its complete lifecycle: hardware, SDK/driver, launch/configuration, build/install/deploy, start/stop, interfaces, integration, tests/acceptance, diagnosis, recovery and rollback. Reuse it; do not wait for the user to recall engineering history.
- GitHub woruqingshan/Cable_robot, branch feat/real-operation-pipeline, is the formal source of truth. Each participating JetRover/AutoDL checkout must verify repository identity, protect uncommitted work, fetch and safely synchronize before development. Do not depend on historical Mac checkouts or local bundles.
- Distinguish Git HEAD, compiled overlay, deployment assets and the source actually loaded by running processes. Historical experiments and PIDs are not current runtime facts.
- For network, Git, dependency or model failures: consult existing documentation, diagnose network/DNS/proxy/authentication/resources, reuse verified configuration, verify connectivity, then resume. Never repeat an undiagnosed failure or blindly reinstall dependencies, rebuild environments or download checkpoints. Concrete environment/proxy paths belong in DEVELOPMENT_ENVIRONMENT.
- RRC has exactly one serial owner. Driver switching and complete bringup that can run init_pose require explicit on-site authorization. Do not use command caches as measured feedback, stale images/Pulses as current data, or raw VLA output as executable motion.
- Distinguish IMPLEMENTED, SOFTWARE_PASS, LIVE_PASS, PASS_WITH_LIMITATIONS, BLOCKED and NOT_RUN. Software checks, genuine model inference, hardware acceptance and task success are different claims.
- Prefer the smallest necessary change. Keep sensor bringup independent of robot motion. Cameras are started/stopped on demand; do not add boot services, automatic restarts or permanent system changes without explicit task authorization.
- At each task end record build/deployment, start/stop, actual-state checks, reboot recovery, devices/dependencies/proxies, failures, verified solutions and outstanding acceptance. Capture reusable procedures in traceable launch/configuration/scripts where useful, without unnecessary automation.
- Documentation ownership: PROJECT_CONTEXT = stable research scope; DEVELOPMENT_STATUS = sole maintained current snapshot, acceptance, blockers and next work; DEVELOPMENT_ENVIRONMENT = actual environments/paths/dependencies/deployment; module README/runbook = operations/diagnosis; scripts/configuration/tests = executable engineering knowledge. Keep this file short and stable.
- Never commit passwords, tokens, private keys, proxy subscriptions, model weights or large raw experiment data.

## Development and delivery

- Context → Implement → Verify → Document → Commit/Push → Handoff. For each independent development task, update the Current Snapshot and keep detailed evidence in the existing module report/results directories. Record experiment ID/date, Git and loaded code identity, inputs, equipment, method, acceptance criteria, measurements, failures, limits and next steps. A short Markdown note suffices for small trials.
- The user authorizes ordinary commits and pushes of completed task changes to the current development branch without repeated approval. Run relevant tests, review the diff, scope, file sizes and sensitive content, then commit, push normally and verify the remote SHA. Never force-push, overwrite unrelated work or bypass permissions. Keep local commits on failure and report what remains unpublished. Hand off the SHA, links, results and unfinished work. Historical publication preferences do not override this workflow.
- Publication does not authorize sensitive data disclosure, motion or driver changes. Only interpreted, retargeted, quantized and independently checked candidates may run inside a specific on-site approved envelope. One batch approval can cover multiple segments with fresh measured feedback gates. Halt on faults, unexpected motion or boundary violations. Obtain separate on-site confirmation for driver switches, bringup that may initialize pose and new contact tasks.

## JetRover 实验环境恢复

- 纯离线任务无需恢复真机。真机任务先运行 `~/jet status`，READY 时复用，不重复启动服务。
- 需要恢复时先取得现场确认，再运行 `~/jet start`。仅在统一入口失败时针对具体失败模块诊断，不自行重建启动流程，不重复切换驱动或重启整车。
- READY 仅表示观测就绪。运动仍须独立准入与现场授权。
- Mac 可使用 `deployment/local/JetRover.command`，预配置 SSH 别名 jetrover 或设置 JETROVER_SSH_HOST，并先核验主机密钥。仅本地转发 18765/18767 到车端 8765/8767。连接参数和凭据留在本机。

- `~/jet teach` 当前仅用于 1208 只读状态及示教预演。SET、JOG 不发布，STOP 不代替硬件急停。只有显式 ~/jet teach --manual 可手动发令，必须现场批准具体运动范围。正式实验使用独立审核流程，见 docs/MANUAL_TEACH.md。

## Engineering Simplicity and Experiment Execution

- This real-robot research prototype prioritizes the research question, usability and experiment throughput. Apply KISS and YAGNI. Prefer existing interfaces and the simplest solution that preserves physical safeguards and hardware fault handling.
- Keep ordinary motion, research measurement and targeted diagnostics separate. Record data quality independently from permission to move. Never silently promote a diagnostic experiment to a prerequisite for other tasks.
- Reuse prior validation when conditions are unchanged. Read current hardware state live. When a software rule blocks a run, examine its purpose and evidence before asking anyone to repeat the procedure.
- For any new blocking rule document the problem, observed failure, threshold source, why existing controls are insufficient and cost to normal runs.
- Do not default to long stationary captures, repeated settling gates, repeated authorization, indefinite waits, automatic motion retries or returns, unrelated diagnostics or complex state machines.
- A disappointing result alone does not justify extra research phases. For requested hardware experiments, offline calculations support live execution. Report any unexecuted motion and its concrete blocker.

## Project startup and live VLA

- 常规项目启动使用 ~/jet start，默认目标为 B。仅在用户明确要求不调姿时使用 --pose none。启动可能产生真实运动，按现场确认范围执行。READY 时不重复初始化，除非用户明确要求调姿。不要把带运动的启动写入开机服务。
- 普通端云任务直接采集现场双图与实测反馈。初始目标可只在环境相机中出现。推理、动作审核和发令分开。实验用扰动、回放、过期观测输出不进入控制。现场确认并复核新鲜状态后，使用确认的执行时域。每个子步从新鲜实测起点独立求解和检查，前缀结束后复采。几何危险停发并锁定，硬件故障或人工停止不得自动恢复。

## Test limits and operator decisions

Before live testing, disclose active experimental bounds, units, source, stop conditions and effects on results. Never describe inherited values as operator-approved without evidence. Ask the operator before adding or changing experimental restrictions, scaling or workspace. Do not silently inherit limits from unrelated experiments. Distinguish device/URDF constraints from experimental policy. Do not request repeated approval for unchanged, agreed batches.

- VLA 以 YAML 和显式 CLI 为准。禁止自行增加实验限制。区分完整动作块、部分前缀、拒绝和只读推理。
