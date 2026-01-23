/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2020 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
* Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
* the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License along with ORB-SLAM3.
* If not, see <http://www.gnu.org/licenses/>.
*/


#include<iostream>
#include<algorithm>
#include<fstream>
#include<chrono>
#include<sys/stat.h>
#include<sys/types.h>
#include<sstream>

#include<ros/ros.h>
#include <cv_bridge/cv_bridge.h>

#include<opencv2/core/core.hpp>

#include"../../../include/System.h"

using namespace std;

// Helper function to create directory recursively (like mkdir -p)
bool createDirectoryRecursive(const string& path)
{
    struct stat info;
    if(stat(path.c_str(), &info) == 0)
    {
        // Path exists, check if it's a directory
        return (info.st_mode & S_IFDIR) != 0;
    }
    
    // Path doesn't exist, create parent directories first
    size_t pos = path.find_last_of('/');
    if(pos != string::npos && pos > 0)
    {
        string parent = path.substr(0, pos);
        if(!createDirectoryRecursive(parent))
        {
            return false;
        }
    }
    
    // Create this directory
    return (mkdir(path.c_str(), 0755) == 0);
}

class ImageGrabber
{
public:
    ImageGrabber(ORB_SLAM3::System* pSLAM):mpSLAM(pSLAM){}

    void GrabImage(const sensor_msgs::ImageConstPtr& msg);

    ORB_SLAM3::System* mpSLAM;
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "Mono");
    ros::start();

    if(argc < 3 || argc > 4)
    {
        cerr << endl << "Usage: rosrun ORB_SLAM3 Mono path_to_vocabulary path_to_settings [path_to_map_or_trajectory]" << endl;
        cerr << "  path_to_map_or_trajectory (optional): " << endl;
        cerr << "    - .bin file: Full map file (recommended for loop closure)" << endl;
        cerr << "    - .txt file: TUM format trajectory file (limited loop closure support)" << endl;
        ros::shutdown();
        return 1;
    }    

    // Create SLAM system. It initializes all system threads and gets ready to process frames.
    // If a map file is provided, it will be loaded in the constructor via strLoadingFile parameter
    string mapOrTrajFile = "";
    if(argc == 4)
    {
        mapOrTrajFile = argv[3];
    }
    
    ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::MONOCULAR, true, 0, "", mapOrTrajFile);

    // If file provided and not loaded in constructor (e.g., trajectory file), load it
    if(argc == 4 && mapOrTrajFile.find(".bin") == string::npos)
    {
        // Assume it's a trajectory file
        SLAM.LoadTrajectoryTUM(mapOrTrajFile);
    }

    ImageGrabber igb(&SLAM);

    ros::NodeHandle nodeHandler;
    ros::NodeHandle privateNh("~");
    
    // Get save directory from ROS parameter, default to current directory
    string saveDir = "";
    privateNh.param<string>("save_dir", saveDir, "");
    
    // If save directory specified, ensure it ends with '/'
    if(!saveDir.empty() && saveDir.back() != '/')
    {
        saveDir += "/";
    }
    
    // Create save directory if it doesn't exist (recursively)
    if(!saveDir.empty())
    {
        // Remove trailing slash for directory creation check
        string dirPath = saveDir;
        if(dirPath.back() == '/')
        {
            dirPath = dirPath.substr(0, dirPath.length() - 1);
        }
        
        if(!createDirectoryRecursive(dirPath))
        {
            ROS_WARN("Failed to create save directory: %s. Using current directory.", saveDir.c_str());
            saveDir = "";
        }
        else
        {
            ROS_INFO("Save directory ready: %s", saveDir.c_str());
        }
    }
    
    ros::Subscriber sub = nodeHandler.subscribe("/camera/image_raw", 1, &ImageGrabber::GrabImage,&igb);

    ros::spin();

    // Stop all threads
    SLAM.Shutdown();

    // Save camera trajectory
    string trajFile = saveDir + "KeyFrameTrajectory.txt";
    SLAM.SaveKeyFrameTrajectoryTUM(trajFile);
    ROS_INFO("Saved trajectory to: %s", trajFile.c_str());
    
    // Save complete map for later loading with full loop closure support
    string mapFile = saveDir + "ORB_SLAM3_Map.bin";
    SLAM.SaveMap(mapFile);
    ROS_INFO("Saved map to: %s", mapFile.c_str());

    ros::shutdown();

    return 0;
}

void ImageGrabber::GrabImage(const sensor_msgs::ImageConstPtr& msg)
{
    // Copy the ros image message to cv::Mat.
    cv_bridge::CvImageConstPtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvShare(msg);
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    mpSLAM->TrackMonocular(cv_ptr->image,cv_ptr->header.stamp.toSec());
}


