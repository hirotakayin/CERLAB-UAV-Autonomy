/*
	FILE: dynamicNavigation.h
	------------------------
	dynamic navigation header file in simulation
*/

#ifndef AUTOFLIGHT_DYNAMIC_NAVIGATION_H
#define AUTOFLIGHT_DYNAMIC_NAVIGATION_H

#include <autonomous_flight/simulation/flightBase.h>
#include <map_manager/dynamicMap.h>
#include <onboard_detector/fakeDetector.h>
#include <global_planner/rrtOccMap.h>
#include <trajectory_planner/polyTrajOccMap.h>
#include <trajectory_planner/piecewiseLinearTraj.h>
#include <trajectory_planner/bsplineTraj.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/String.h>

namespace AutoFlight{
	class dynamicNavigation : public flightBase{
	private:
		std::shared_ptr<mapManager::dynamicMap> map_;
		std::shared_ptr<onboardDetector::fakeDetector> detector_;
		std::shared_ptr<globalPlanner::rrtOccMap<3>> rrtPlanner_;
		std::shared_ptr<trajPlanner::polyTrajOccMap> polyTraj_;
		std::shared_ptr<trajPlanner::pwlTraj> pwlTraj_;
		std::shared_ptr<trajPlanner::bsplineTraj> bsplineTraj_;

		ros::Timer plannerTimer_;
		ros::Timer replanCheckTimer_;
		ros::Timer trajExeTimer_;
		ros::Timer visTimer_;
		ros::Timer freeMapTimer_;
		ros::Timer hoverGuardTimer_;

		ros::Publisher rrtPathPub_;
		ros::Publisher polyTrajPub_;
		ros::Publisher pwlTrajPub_;
		ros::Publisher bsplineTrajPub_;
		ros::Publisher inputTrajPub_;
		ros::Publisher eventPub_; // dynamicNavigation/event: planner stops, hover guard actions
		ros::Subscriber flowObstacleSub_;

		// parameters
		bool useFakeDetector_;
		std::string obstacleSource_; // dynamic obstacles from: "detector" (depth camera, dynamicMap), "fake" (ground truth), "flow" (360 camera flow, /opti360/obstacles), "both" (detector + uncovered flow)
		double flowObstacleTimeout_; // s: flow obstacles older than this are dropped
		bool hoverGuard_; // while stopped mid-mission: sidestep movers about to reach the drone, retry the plan after hoverRetryTime_
		double hoverRetryTime_;
		bool hoverGuardInflight_; // in flight (independent of hoverGuard_): drop a trajectory that a mover will reach within hoverGuardInflightHorizon_ s
		double hoverGuardInflightHorizon_;
		double hoverGuardHorizon_; // s: look-ahead for movers
		double hoverGuardMargin_; // m: clearance kept beyond drone radius + obstacle half size
		double hoverGuardStep_; // m: sidestep length
		ros::Time stoppedSince_;
		bool wasStopped_ = false;
		bool evading_ = false;
		double flowMergeDist_; // m: source both: flow obstacles within this of a depth obstacle are dropped
		bool useGlobalPlanner_;
		bool noYawTurning_;
		bool useYawControl_;
		double desiredVel_;
		double desiredAcc_;
		double desiredAngularVel_;
		double replanTimeForDynamicObstacle_;
		std::string trajSavePath_;

		// navigation data
		bool replan_ = false;
		bool needGlobalPlan_ = false;
		bool globalPlanReady_ = false;
		nav_msgs::Path rrtPathMsg_;
		nav_msgs::Path polyTrajMsg_;
		nav_msgs::Path pwlTrajMsg_;
		nav_msgs::Path bsplineTrajMsg_;
		nav_msgs::Path inputTrajMsg_;
		bool trajectoryReady_ = false;
		ros::Time trajStartTime_;
		double trajTime_; // current trajectory time
		double prevInputTrajTime_ = 0.0;
		trajPlanner::bspline trajectory_; // trajectory data for tracking
		double facingYaw_;
		bool firstTimeSave_ = false;
		bool lastDynamicObstacle_ = false;
		ros::Time lastDynamicObstacleTime_;
		std::vector<onboardDetector::box3D> flowObstacles_; // latest /opti360/obstacles (centre, size, velocity)
		ros::Time flowObstacleTime_;
		



	public:
		dynamicNavigation(const ros::NodeHandle& nh);
		void initParam();
		void initModules();
		void registerPub();
		void registerCallback();

		void plannerCB(const ros::TimerEvent&);
		void replanCheckCB(const ros::TimerEvent&);
		void trajExeCB(const ros::TimerEvent&);
		void visCB(const ros::TimerEvent&);
		void event(const std::string& s, bool print=true); // print and publish on dynamicNavigation/event
		void hoverGuardCB(const ros::TimerEvent&); // hover_guard: sidestep and retry while stopped
		void freeMapCB(const ros::TimerEvent&); // using fake detector or flow obstacles
		void flowObstacleCB(const std_msgs::Float32MultiArrayConstPtr& msg);
		void collectDynamicObstacles(std::vector<Eigen::Vector3d>& obstaclesPos, std::vector<Eigen::Vector3d>& obstaclesVel, std::vector<Eigen::Vector3d>& obstaclesSize);

		void run();	
		void getStartEndConditions(std::vector<Eigen::Vector3d>& startEndConditions);	
		bool hasCollision();
		bool hasDynamicCollision();
		double computeExecutionDistance();
		bool replanForDynamicObstacle();
		nav_msgs::Path getCurrentTraj(double dt);
		nav_msgs::Path getRestGlobalPath();
		void getDynamicObstacles(std::vector<Eigen::Vector3d>& obstaclesPos, std::vector<Eigen::Vector3d>& obstaclesVel, std::vector<Eigen::Vector3d>& obstaclesSize);
	};
}

#endif