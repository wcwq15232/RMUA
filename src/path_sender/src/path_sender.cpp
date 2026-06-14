#ifndef _PATH_SENDER_CPP_
#define _PATH_SENDER_CPP_

#include <yaml-cpp/yaml.h>
#include "path_sender.hpp"
#include <filesystem>
#include <ros/package.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

bool debug = true;
int main(int argc, char **argv)
{

    ros::init(argc, argv, "path_sender"); // 初始化ros 节点，命名为 basic
    ros::NodeHandle n;                    // 创建node控制句柄

    PathSender go(&n);

    // n.getParam("paths",paths);
    return 0;
}

std::vector<std::vector<geometry_msgs::Point>> loadPathsFromYAML(const std::string &filename)
{
    std::vector<std::vector<geometry_msgs::Point>> paths;

    try
    {
        YAML::Node config = YAML::LoadFile(filename);
        if (!config["paths"])
        {
            ROS_ERROR("YAML file does not contain 'paths' key.");
            return paths;
        }

        for (const auto &path_node : config["paths"])
        {
            std::vector<geometry_msgs::Point> path;
            for (const auto &point_node : path_node.second)
            {
                if (point_node.size() != 3)
                {
                    ROS_WARN("Invalid point format, skipping.");
                    continue;
                }

                geometry_msgs::Point point;
                point.x = point_node[0].as<double>();
                point.y = point_node[1].as<double>();
                point.z = point_node[2].as<double>();

                // std::cout << "Point: " << point.x << ", " << point.y << ", " << point.z << std::endl;

                path.push_back(point);
            }
            paths.push_back(path);
        }
    }
    catch (const YAML::Exception &e)
    {
        ROS_ERROR("Error loading YAML file: %s", e.what());
    }

    return paths;
}
void PathSender::POintSet()
{
    for (int i = 0; i < 13; ++i)
    {
        station[i].x = station_[i].x;
        station[i].y = station_[i].y;
        station[i].z = station_[i].z;

        Transit_hub[i].x = Transit_hub_[i].x;
        Transit_hub[i].y = Transit_hub_[i].y;
        Transit_hub[i].z = Transit_hub_[i].z;

        end_point[i].x = end_point_[i].x;
        end_point[i].y = end_point_[i].y;
        end_point[i].z = end_point_[i].z;
    }
}
static std::vector<geometry_msgs::Point> buildDebugPath()
{
    std::vector<geometry_msgs::Point> v;
    v.reserve(103);
    auto add = [&v](double x, double y, double z) {
        geometry_msgs::Point p;
        p.x = x; p.y = y; p.z = z;
        v.push_back(p);
    };
    add( 38.689055,-0.476049,5.0);   // 1
    add( 57.734347,-1.148456,7.4);   // 2
    add( 79.601332,-1.982443,7.8);   // 3
    add( 102.083090,-4.871889,7.8);  // 4
    add( 121.453360,-5.652571,7.8);  // 5
    add( 143.427138,-6.536433,8.6);  // 6
    add( 162.695738,-6.186456,10); // 7
    add( 183.972914,-4.396139,11.181746); // 8
    add( 205.398726,-0.875022,13.072158); // 9
    add( 227.462873,4.882135,14.610395);  // 10
    add( 245.137860,17.664026,17.752497); // 11
    add( 256.653668,29.125058,20.296574); // 12
    add( 271.247203,48.718513,23.848360); // 13
    add( 278.454325,65.996304,26.964611); // 14
    add( 288.194345,83.564145,30.785717); // 15
    add( 301.044868,101.472303,35.11074); // 16
    add( 316.540839,115.362891,40.44220); // 17
    add( 331.732886,125.081191,47.20208); // 18
    add( 350.763861,134.144227,53.69480); // 19
    add( 371.434576,139.407808,60.30664); // 20
    add( 391.875524,142.883182,67.78014); // 21
    add( 410.300328,143.900150,76.20492); // 22
    add( 430.641698,143.499151,83.49686); // 23
    add( 449.921270,140.956076,92.09584); // 24
    add( 469.957098,138.352852,99.30151); // 25
    add( 487.518835,134.210275,107.0278); // 26
    add( 505.272467,130.122828,115.8797); // 27
    add( 526.036414,125.249675,121.9504); // 28
    add( 544.596411,120.357106,128.5699); // 29
    add( 563.776954,112.842756,130.7721); // 30
    add( 584.268410,103.065009,131.6944); // 31
    add( 601.573830,95.902939,133.54396); // 32
    add( 616.614724,89.113862,135.8); // 33
    add( 633.478738,81.599352,135.8); // 34

    add( 707.230143,46.863379,134.8); // 35

    add( 707.554852,25.532349,134.8); // 36
    add( 707.389875,18.162669,134.8); // 37
    add( 703.865889,-1.423756,134.7); // 38
    add( 699.016342,-23.150196,134.5); // 39
    add( 693.156053,-42.999895,134.5); // 40
    add( 687.356310,-64.602038,133.5); // 41
    add( 684.273182,-86.285655,133.5); // 42
    add( 686.735890,-106.778628,129.798); // 43
    add( 691.027151,-127.823611,128.041); // 44
    add( 696.765373,-148.997141,125.753); // 45
    add( 697.041984,-148.960123,125.375); // 46
    add( 703.274346,-169.080698,122.816); // 47
    add( 709.737360,-189.806405,118.921); // 48
    add( 715.179195,-209.483605,114.680); // 49
    add( 720.262265,-228.789696,107.602); // 50
    add( 723.007993,-247.765038,99.2462); // 51
    add( 725.016601,-267.668312,89.5661); // 52
    add( 726.961121,-286.300697,80.1073); // 53
    add( 728.200380,-305.261635,70.7008); // 54
    add( 727.847415,-325.274635,61.7537); // 55
    add( 724.932499,-345.284401,54.0124); // 56
    add( 720.840093,-365.617226,48.1334); // 57
    add( 712.759833,-386.120706,43.7288); // 58
    add( 702.581672,-404.066690,40.0651); // 59
    add( 689.081673,-420.242625,37.9792); // 60
    add( 672.911447,-435.439861,36.4589); // 61
    add( 657.102000,-449.185833,35.3562); // 62
    add( 639.528209,-462.163160,34.7843); // 63
    add( 621.605358,-473.904830,34.5062); // 64
    add( 603.049573,-486.054916,33); // 65
    add( 585.058790,-496.906480,33); // 66
    add( 566.814344,-507.100573,33); // 67

    // add( 543.869936,-520.721991,32.4145); // 68
    add( 545,-519, 32); // 68 1

    add( 566.814344,-507.100573,33); // 69
    add( 585.058790,-496.906480,34.7264); // 70
    add( 603.049573,-486.054916,35.4636); // 71
    add( 621.605358,-473.904830,36.0062); // 72
    add( 639.528209,-462.163160,36.2843); // 73
    add( 657.102000,-449.185833,36.8562); // 74
    add( 672.911447,-435.439861,37.9589); // 75
    add( 689.081673,-420.242625,39.4792); // 76
    add( 702.581672,-404.066690,41.5651); // 77
    add( 712.759833,-386.120706,45.2288); // 78
    add( 720.840093,-365.617226,49.6334); // 79
    add( 724.932499,-345.284401,55.5124); // 80
    add( 727.847415,-325.274635,63.2537); // 81
    add( 728.200380,-305.261635,72.2008); // 82
    add( 726.961121,-286.300697,81.6073); // 83
    add( 725.016601,-267.668312,91.0661); // 84
    add( 723.007993,-247.765038,100.746); // 85
    add( 720.262265,-228.789696,109.102); // 86
    add( 715.179195,-209.483605,116.180); // 87
    add( 709.737360,-189.806405,120.421); // 88
    add( 703.274346,-169.080698,124.316); // 89
    add( 697.041984,-148.960123,126.875); // 90
    add( 696.765373,-148.997141,127.253); // 91
    add( 691.027151,-127.823611,129.541); // 92
    add( 686.735890,-106.778628,131.298); // 93
    add( 684.273182,-86.285655,133.6973); // 94
    add( 687.356310,-64.602038,134.4662); // 95
    add( 693.156053,-42.999895,134.1842); // 96
    add( 699.016342,-23.150196,134.3027); // 97
    add( 703.865889,-1.423756,134.29241); // 98
    add( 707.389875,18.162669,134.56073); // 99
    add( 708.481061,25.853509,134.01882); // 100
    add( 704.131145,45.516772,134.04135); // 101
    return v;
}

PathSender::PathSender(ros::NodeHandle *nh)
{
    POintSet();
    debug_path = buildDebugPath();
    paths = loadPathsFromYAML(
        ros::package::getPath("path_sender") + "/config/paths.yaml");
    if (!debug) {
        initial_pose_suber = nh->subscribe<geometry_msgs::PoseStamped>("/airsim_node/initial_pose", 1, std::bind(&PathSender::initial_pose_cb, this, std::placeholders::_1)); // 官方提供的起点
        end_pose_suber = nh->subscribe<geometry_msgs::PoseStamped>("/airsim_node/end_goal", 1, std::bind(&PathSender::end_pose_cb, this, std::placeholders::_1));             // 官方提供的终点
        gps_pose_suber = nh->subscribe<geometry_msgs::PoseStamped>("/airsim_node/drone_1/gps", 1, std::bind(&PathSender::gps_pose_cb, this, std::placeholders::_1));
    }

    // 无人机信息通过如下命令订阅，当收到消息时自动回调对应的函数
    
    timer = nh->createTimer(ros::Duration(1.0), &PathSender::timeCB, this);

    waypoint_publisher = nh->advertise<path_sender::WayPoints>("/waypoints", 1);
    edited_gps_publisher = nh->advertise<geometry_msgs::PoseWithCovarianceStamped>("/airsim_node/drone_1/edited_gps", 1);

    ros::spin();
}

PathSender::~PathSender()
{
}

void PathSender::initial_pose_cb(const geometry_msgs::PoseStamped::ConstPtr &msg)
{

    //   if(end_num==3){
    //     initial_num=1;
    //   }
    initial_num_get = true;
}

void PathSender::end_pose_cb(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
    std::cout << "end_num_get:" << end_num_get << " end_num=" << end_num << std::endl;
    std::cout << "initial_num_get:" << initial_num_get << " init_num=" << initial_num << std::endl;

    for (int i = 1; i <= 12; i++)
    {
        if (abs(msg->pose.position.x - station[i].x) < 15)
        {
            end_num = i;
            end_num_get = true;
            //   switch(end_num){
            //     case 3:
            //       initial_num=1;
            //       initial_num_get =true;
            //       break;
            //     case 5:
            //       initial_num=3;
            //       initial_num_get =true;
            //       break;
            // }
            break;
        }
    }
}
void PathSender::gps_pose_cb(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
    geometry_msgs::PoseWithCovarianceStamped edited_gps;
    edited_gps.header.stamp = ros::Time::now();
    edited_gps.header.frame_id = "map";
    edited_gps.pose.pose = msg->pose;

    // static tf2_ros::TransformBroadcaster br;
    // geometry_msgs::TransformStamped transformStamped;

    // transformStamped.header.stamp = ros::Time::now();
    // transformStamped.header.frame_id = "gps";
    // transformStamped.child_frame_id = "drone";
    // transformStamped.transform.translation.x = msg->pose.position.x;
    // transformStamped.transform.translation.y = msg->pose.position.y;
    // transformStamped.transform.translation.z = msg->pose.position.z;
    // transformStamped.transform.rotation = msg->pose.orientation;

    // br.sendTransform(transformStamped);

    // edited_gps.pose.pose.position.y = -edited_gps.pose.pose.position.y;
    // edited_gps.pose.pose.position.z = -edited_gps.pose.pose.position.z;

    // for (int i = 0; i < 36; ++i) {
    //   edited_gps.pose.covariance[i] = 0.0;
    // }
    // // Example covariance values, adjust as needed
    edited_gps.pose.covariance[0] = 1e-7;  // x
    edited_gps.pose.covariance[7] = 1e-7;  // y
    edited_gps.pose.covariance[14] = 1e-7; // z
    edited_gps.pose.covariance[21] = 0.1;  // roll
    edited_gps.pose.covariance[28] = 0.1;  // pitch
    edited_gps.pose.covariance[35] = 0.1;  // yaw
    // tf2::Quaternion q;
    // tf2::fromMsg(edited_gps.pose.pose.orientation, q);
    // tf2::Matrix3x3 m(q);

    // tf2::Matrix3x3 transform(
    //   1, 0, 0,
    //   0, -1, 0,
    //   0, 0, -1
    // );

    // m = transform * m * transform;

    // tf2::Quaternion new_q;
    // m.getRotation(new_q);

    // edited_gps.pose.pose.orientation = tf2::toMsg(new_q);

    edited_gps_publisher.publish(edited_gps);
}

void PathSender::timeCB(const ros::TimerEvent &event)
{
    path_sender::WayPoints msg;
    if (debug)
    {
        msg.points = debug_path;
    }
    else if (end_num_get)
    {
        static int last_end_num = 1;
        if (end_num != last_end_num)
        {
            initial_num = last_end_num;
            last_end_num = end_num;
        }
        path.clear();
        path = paths[initial_num - 1];
        // path.emplace_back(Transit_hub[initial_num]);
        // path.emplace_back(Transit_hub[end_num]);

        std::vector<geometry_msgs::Point> temp_path = paths[end_num - 1];
        std::reverse(temp_path.begin(), temp_path.end());
        path.insert(path.end(), temp_path.begin(), temp_path.end());

        //   path.emplace_back(end_point[end_num]);//终点后面一点
        //   geometry_msgs::Point temp_point;
        //   temp_point.x=end_point[end_num].x;
        //   temp_point.y=end_point[end_num].y;
        //   temp_point.z=end_point[end_num].z;

        msg.points = path;
    }
    waypoint_publisher.publish(msg);

}

#endif
