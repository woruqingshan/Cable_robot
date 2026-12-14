// Offline stdio adapters only: official MoveIt KDL plugin and official TRAC-IK API.
// No controller, trajectory publisher, planning scene or custom IK implementation.
#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/kinematics_base/kinematics_base.h>
#include <pluginlib/class_loader.hpp>
#include <urdf_parser/urdf_parser.h>
#include <srdfdom/model.h>
#include <kdl_parser/kdl_parser.hpp>
#include <openssl/sha.h>
#include <nlohmann/json.hpp>
#ifdef R3D_HAS_TRAC
#include <trac_ik/trac_ik.hpp>
#endif
#include <ctime>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
using J=nlohmann::json;
void need(bool b,const char* s){if(!b)throw std::runtime_error(s);}
std::string hash(const std::string& s){unsigned char d[SHA256_DIGEST_LENGTH];SHA256(reinterpret_cast<const unsigned char*>(s.data()),s.size(),d);std::ostringstream o;for(auto c:d)o<<std::hex<<std::setw(2)<<std::setfill('0')<<int(c);return o.str();}
double cpu(){timespec t{};clock_gettime(CLOCK_PROCESS_CPUTIME_ID,&t);return t.tv_sec+t.tv_nsec*1e-9;}
J matrix(const Eigen::Isometry3d& t){J a=J::array();for(int r=0;r<4;r++){J b=J::array();for(int c=0;c<4;c++)b.push_back(t.matrix()(r,c));a.push_back(b);}return a;}
int main(int argc,char** argv){
 rclcpp::init(argc,argv);int exit_code=0;
 std::shared_ptr<moveit::core::RobotModel> model;
 std::unique_ptr<pluginlib::ClassLoader<kinematics::KinematicsBase>> loader;
 std::shared_ptr<kinematics::KinematicsBase> kdl;
 rclcpp::Node::SharedPtr node;
 KDL::Chain chain;KDL::JntArray lower,upper;
 std::vector<std::string> order;std::string solver,mode,tip,base,model_hash;
 double timeout=.02;int max_iterations=500;
 std::string line;
 while(std::getline(std::cin,line)){
  try{
   auto in=J::parse(line);const auto op=in.at("op").get<std::string>();
   if(op=="close"){std::cout<<J({{"ok",true},{"closed",true}}).dump()<<std::endl;break;}
   if(op=="initialize"){
    need(!model,"already initialized");
    auto xml=in.at("urdf_xml").get<std::string>();model_hash=hash(xml);
    need(model_hash==in.at("urdf_sha256"),"model hash mismatch");
    need(xml.find("<!DOCTYPE")==std::string::npos && xml.find("<!ENTITY")==std::string::npos,"DTD forbidden");
    auto u=urdf::parseURDF(xml);need(bool(u),"invalid URDF");
    auto s=std::make_shared<srdf::Model>();need(s->initString(*u,in.at("srdf_xml")),"invalid SRDF");
    model=std::make_shared<moveit::core::RobotModel>(u,s);
    base=in.at("base_frame");tip=in.at("tip_frame");solver=in.at("solver");mode=in.at("mode");timeout=in.at("timeout_s");max_iterations=in.value("max_iterations",500);
    need(base=="base_link" && tip=="r3d_tcp","unexpected frames");
    need(mode=="full_pose" || mode=="position_only","unsupported mode");
    need(std::isfinite(timeout) && timeout>0 && timeout<=2 && max_iterations>=1 && max_iterations<=2000,"invalid budget");
    const auto* group=model->getJointModelGroup("r3d_arm");need(group && group->isChain(),"five-joint chain required");
    order=group->getVariableNames();need(order==in.at("joint_order").get<std::vector<std::string>>() && order.size()==5,"joint order mismatch");
    KDL::Tree tree;need(kdl_parser::treeFromUrdfModel(*u,tree) && tree.getChain(base,tip,chain),"chain extraction failed");
    need(chain.getNrOfJoints()==5,"five active joints required");lower.resize(5);upper.resize(5);
    for(int i=0;i<5;i++){const auto& b=model->getVariableBounds(order[i]);need(b.position_bounded_,"bounded joints required");lower(i)=b.min_position_;upper(i)=b.max_position_;}
    if(solver=="moveit_kdl"){
     rclcpp::NodeOptions opts;opts.start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false);
     node=std::make_shared<rclcpp::Node>("r3d_offline_ik",opts);
     node->declare_parameter("robot_description_kinematics.r3d_arm.position_only_ik",mode=="position_only");
     node->declare_parameter("robot_description_kinematics.r3d_arm.max_solver_iterations",max_iterations);
     node->declare_parameter("robot_description_kinematics.r3d_arm.epsilon",1e-5);
     loader=std::make_unique<pluginlib::ClassLoader<kinematics::KinematicsBase>>("moveit_core","kinematics::KinematicsBase");
     kdl=loader->createSharedInstance("kdl_kinematics_plugin/KDLKinematicsPlugin");
     need(kdl->initialize(node,*model,"r3d_arm",base,{tip},.005),"KDL initialize failed");
     need(kdl->getJointNames()==order,"plugin joint order mismatch");
    }else if(solver=="trac_ik"){
#ifndef R3D_HAS_TRAC
     throw std::runtime_error("TRAC-IK not built");
#endif
    }else throw std::runtime_error("unknown solver");
    J limits=J::array();for(int i=0;i<5;i++)limits.push_back({lower(i),upper(i)});
    std::cout<<J({{"ok",true},{"solver",solver},{"mode",mode},{"moveit_version",R3D_MOVEIT_VERSION},{"urdf_sha256",model_hash},{"joint_order",order},{"limits",limits},{"offline_only",true}}).dump()<<std::endl;continue;
   }
   need(op=="solve" && bool(model),"not initialized or unknown operation");
   const auto seed=in.at("seed").get<std::vector<double>>();need(seed.size()==5,"invalid seed");
   for(int i=0;i<5;i++)need(std::isfinite(seed[i]) && seed[i]>=lower(i) && seed[i]<=upper(i),"seed outside limits");
   auto a=in.at("target");need(a.size()==4,"invalid target");Eigen::Isometry3d target=Eigen::Isometry3d::Identity();
   for(int r=0;r<4;r++){need(a.at(r).size()==4,"invalid target row");for(int c=0;c<4;c++){double v=a.at(r).at(c);need(std::isfinite(v),"nonfinite target");target.matrix()(r,c)=v;}}
   need((target.matrix().row(3)-Eigen::RowVector4d(0,0,0,1)).norm()<1e-9 && (target.rotation().transpose()*target.rotation()-Eigen::Matrix3d::Identity()).norm()<1e-7 && std::abs(target.rotation().determinant()-1)<1e-7,"invalid rigid target");
   auto start=std::chrono::steady_clock::now();double started_cpu=cpu();bool success=false;int code=0;std::vector<double> q;
   if(solver=="moveit_kdl"){
    geometry_msgs::msg::Pose p;Eigen::Quaterniond rot(target.rotation());p.position.x=target.translation().x();p.position.y=target.translation().y();p.position.z=target.translation().z();p.orientation.x=rot.x();p.orientation.y=rot.y();p.orientation.z=rot.z();p.orientation.w=rot.w();
    moveit_msgs::msg::MoveItErrorCodes error;kinematics::KinematicsQueryOptions options;options.return_approximate_solution=false;
    success=kdl->searchPositionIK(p,seed,timeout,q,error,options);code=error.val;
   }
#ifdef R3D_HAS_TRAC
   else{
    TRAC_IK::TRAC_IK api(chain,lower,upper,timeout,1e-5,TRAC_IK::Speed);
    KDL::JntArray x(5),y(5);for(int i=0;i<5;i++)x(i)=seed[i];
    KDL::Rotation rot;for(int r=0;r<3;r++)for(int c=0;c<3;c++)rot(r,c)=target.rotation()(r,c);
    KDL::Frame goal(rot,KDL::Vector(target.translation().x(),target.translation().y(),target.translation().z()));
    KDL::Twist bounds=KDL::Twist::Zero();if(mode=="position_only")bounds.rot=KDL::Vector(1e3,1e3,1e3);
    code=api.CartToJnt(x,goal,y,bounds);success=code>=0;if(success)for(int i=0;i<5;i++)q.push_back(y(i));
   }
#endif
   const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(),used_cpu=cpu()-started_cpu;
   if(!success)q=seed;
   need(q.size()==5,"solver returned wrong vector length");
   for(int i=0;i<5;i++)need(std::isfinite(q[i]) && q[i]>=lower(i)-1e-9 && q[i]<=upper(i)+1e-9,"solver returned invalid joint");
   moveit::core::RobotState state(model);state.setToDefaultValues();state.setVariablePositions(order,q);state.update();
   Eigen::Isometry3d pose=state.getGlobalLinkTransform(base).inverse()*state.getGlobalLinkTransform(tip);
   std::cout<<J({{"ok",true},{"q",q},{"success",success},{"native_code",code},{"candidate_source",success?"NATIVE_SOLUTION":"SEED_FALLBACK_NO_SOLUTION"},{"native_failure",success?J(nullptr):J(solver=="moveit_kdl"?"MoveIt error code (not proof of infeasibility)":"TRAC-IK negative code (not proof of infeasibility)")},{"native_fk",matrix(pose)},{"wall_s",wall},{"cpu_s",used_cpu}}).dump()<<std::endl;
  }catch(const std::exception& e){std::cout<<J({{"ok",false},{"error",e.what()}}).dump()<<std::endl;}
 }
 kdl.reset();loader.reset();node.reset();model.reset();rclcpp::shutdown();return exit_code;
}
