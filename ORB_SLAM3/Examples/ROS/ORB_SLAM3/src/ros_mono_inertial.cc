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
#include<vector>
#include<queue>
#include<thread>
#include<mutex>
#include<sys/stat.h>
#include<sys/types.h>
#include<sstream>

#include<ros/ros.h>
#include<cv_bridge/cv_bridge.h>
#include<sensor_msgs/Imu.h>

#include<opencv2/core/core.hpp>

#include"../../../include/System.h"
#include"../include/ImuTypes.h"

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

class ImuGrabber
{
public:
    ImuGrabber(){};
    void GrabImu(const sensor_msgs::ImuConstPtr &imu_msg);

    queue<sensor_msgs::ImuConstPtr> imuBuf;
    std::mutex mBufMutex;
};

class ImageGrabber
{
public:
    ImageGrabber(ORB_SLAM3::System* pSLAM, ImuGrabber *pImuGb, const bool bClahe): mpSLAM(pSLAM), mpImuGb(pImuGb), mbClahe(bClahe){}

    void GrabImage(const sensor_msgs::ImageConstPtr& msg);
    cv::Mat GetImage(const sensor_msgs::ImageConstPtr &img_msg);
    void SyncWithImu();

    queue<sensor_msgs::ImageConstPtr> img0Buf;
    std::mutex mBufMutex;
   
    ORB_SLAM3::System* mpSLAM;
    ImuGrabber *mpImuGb;

    const bool mbClahe;
    cv::Ptr<cv::CLAHE> mClahe = cv::createCLAHE(3.0, cv::Size(8, 8));
};



int main(int argc, char **argv)
{
  ros::init(argc, argv, "Mono_Inertial");
  ros::NodeHandle n("~");
  ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Info);
  bool bEqual = false;
  string trajectoryFile = "";
  if(argc < 3 || argc > 5)
  {
    cerr << endl << "Usage: rosrun ORB_SLAM3 Mono_Inertial path_to_vocabulary path_to_settings [do_equalize] [path_to_trajectory]" << endl;
    cerr << "  do_equalize (optional): 'true' to enable histogram equalization" << endl;
    cerr << "  path_to_trajectory (optional): TUM format trajectory file to load for loop closure" << endl;
    ros::shutdown();
    return 1;
  }

  // Parse optional arguments
  if(argc >= 4)
  {
    std::string arg3(argv[3]);
    if(arg3 == "true" || arg3 == "false")
    {
      // Third argument is do_equalize
      if(arg3 == "true")
        bEqual = true;
      // Check if there's a fourth argument for trajectory
      if(argc == 5)
        trajectoryFile = argv[4];
    }
    else
    {
      // Third argument might be trajectory file (if do_equalize not provided)
      trajectoryFile = arg3;
    }
  }

  // Create SLAM system. It initializes all system threads and gets ready to process frames.
  // If a map file is provided, it will be loaded in the constructor
  string mapFile = "";
  if(!trajectoryFile.empty() && trajectoryFile.find(".bin") != string::npos)
  {
    mapFile = trajectoryFile;
    trajectoryFile = ""; // Clear trajectoryFile so we don't load it twice
  }
  
  ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::IMU_MONOCULAR, true, 0, "", mapFile);

  // Load trajectory if provided (and not a map file)
  if(!trajectoryFile.empty())
  {
    SLAM.LoadTrajectoryTUM(trajectoryFile);
  }

  // Get save directory from ROS parameter, default to current directory
  string saveDir = "";
  n.param<string>("save_dir", saveDir, "");
  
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

  ImuGrabber imugb;
  ImageGrabber igb(&SLAM,&imugb,bEqual); // TODO
  
  // Maximum delay, 5 seconds
  ros::Subscriber sub_imu = n.subscribe("/imu", 1000, &ImuGrabber::GrabImu, &imugb); 
  ros::Subscriber sub_img0 = n.subscribe("/camera/image_raw", 100, &ImageGrabber::GrabImage,&igb);

  std::thread sync_thread(&ImageGrabber::SyncWithImu,&igb);

  ros::spin();
  
  // Stop all threads and save map
  SLAM.Shutdown();
  
  // Save camera trajectory
  string trajFile = saveDir + "KeyFrameTrajectory.txt";
  SLAM.SaveKeyFrameTrajectoryTUM(trajFile);
  ROS_INFO("Saved trajectory to: %s", trajFile.c_str());
  
  // Save complete map for later loading with full loop closure support
  string saveMapFile = saveDir + "ORB_SLAM3_Map.bin";
  SLAM.SaveMap(saveMapFile);
  ROS_INFO("Saved map to: %s", saveMapFile.c_str());

  return 0;
}

void ImageGrabber::GrabImage(const sensor_msgs::ImageConstPtr &img_msg)
{
  mBufMutex.lock();
  if (!img0Buf.empty())
    img0Buf.pop();
  img0Buf.push(img_msg);
  mBufMutex.unlock();
}

cv::Mat ImageGrabber::GetImage(const sensor_msgs::ImageConstPtr &img_msg)
{
  // Copy the ros image message to cv::Mat.
  cv_bridge::CvImageConstPtr cv_ptr;
  try
  {
    cv_ptr = cv_bridge::toCvShare(img_msg, sensor_msgs::image_encodings::MONO8);
  }
  catch (cv_bridge::Exception& e)
  {
    ROS_ERROR("cv_bridge exception: %s", e.what());
  }
  
  if(cv_ptr->image.type()==0)
  {
    return cv_ptr->image.clone();
  }
  else
  {
    std::cout << "Error type" << std::endl;
    return cv_ptr->image.clone();
  }
}

void ImageGrabber::SyncWithImu()
{
  while(1)
  {
    cv::Mat im;
    double tIm = 0;
    if (!img0Buf.empty()&&!mpImuGb->imuBuf.empty())
    {
      tIm = img0Buf.front()->header.stamp.toSec();
      if(tIm>mpImuGb->imuBuf.back()->header.stamp.toSec())
          continue;
      {
      this->mBufMutex.lock();
      im = GetImage(img0Buf.front());
      img0Buf.pop();
      this->mBufMutex.unlock();
      }

      vector<ORB_SLAM3::IMU::Point> vImuMeas;
      mpImuGb->mBufMutex.lock();
      if(!mpImuGb->imuBuf.empty())
      {
        // Load imu measurements from buffer
        vImuMeas.clear();
        while(!mpImuGb->imuBuf.empty() && mpImuGb->imuBuf.front()->header.stamp.toSec()<=tIm)
        {
          double t = mpImuGb->imuBuf.front()->header.stamp.toSec();
          cv::Point3f acc(mpImuGb->imuBuf.front()->linear_acceleration.x, mpImuGb->imuBuf.front()->linear_acceleration.y, mpImuGb->imuBuf.front()->linear_acceleration.z);
          cv::Point3f gyr(mpImuGb->imuBuf.front()->angular_velocity.x, mpImuGb->imuBuf.front()->angular_velocity.y, mpImuGb->imuBuf.front()->angular_velocity.z);
          vImuMeas.push_back(ORB_SLAM3::IMU::Point(acc,gyr,t));
          mpImuGb->imuBuf.pop();
        }
      }
      mpImuGb->mBufMutex.unlock();
      if(mbClahe)
        mClahe->apply(im,im);

      mpSLAM->TrackMonocular(im,tIm,vImuMeas);
    }

    std::chrono::milliseconds tSleep(1);
    std::this_thread::sleep_for(tSleep);
  }
}

void ImuGrabber::GrabImu(const sensor_msgs::ImuConstPtr &imu_msg)
{
  mBufMutex.lock();
  imuBuf.push(imu_msg);
  mBufMutex.unlock();
  return;
}


