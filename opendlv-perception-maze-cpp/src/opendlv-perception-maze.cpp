// [Unchanged headers and includes]
#include <cstdint>
#include <chrono>
#include <iostream>
#include <memory>
#include <mutex>

#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "cluon-complete.hpp"
#include "opendlv-message-standard.hpp"

cv::Point2f getClosestContourCenter(const std::vector<std::vector<cv::Point>> &contours)
{
  int closestY = 0;
  cv::Point2f closestCenter(-1, -1);

  for (const auto &contour : contours)
  {
    if (contour.empty())
      continue;

    cv::Rect boundingBox = cv::boundingRect(contour);
    if (boundingBox.y > closestY)
    {
      closestY = boundingBox.y;
      closestCenter = cv::Point2f(boundingBox.x + boundingBox.width / 2.0f,
                                  boundingBox.y + boundingBox.height / 2.0f);
    }
  }
  std::cout << "Closest center: " << closestCenter.x << ", " << closestCenter.y << std::endl;

  return closestCenter;
}

cv::Point2f filterContours(const std::vector<std::vector<cv::Point>> &contours, cv::Mat &img, const cv::Scalar &contourColor)
{
  int closestY = 0;
  cv::Point2f closestCenter(-1, -1);

  bool correctArea = false;
  bool correctAspectRatio = false;
  double area;
  float aspectRatio;
  cv::Rect boundingBox;

  for (const auto &contour : contours)
  {
    area = cv::contourArea(contour);
    if (area < 50.0)
      continue;
    if (area < 200.0 || area > 5000.0)
    {
      correctArea = false;
    }
    else
    {
      correctArea = true;
    }

    boundingBox = cv::boundingRect(contour);

    aspectRatio = static_cast<float>(boundingBox.height) / boundingBox.width;

    if (aspectRatio > 1.3 && aspectRatio < 2.3)
    { // shape filter (tall-ish cone)
      correctAspectRatio = true;
    }
    else
    {
      correctAspectRatio = false;
    }

    cv::Scalar color;

    // Assign color based on which conditions fail
    if (correctArea && correctAspectRatio)
    {
      color = cv::Scalar(0, 255, 0); // Green: all conditions met
    }
    else if (!correctArea)
    {
      color = cv::Scalar(0, 255, 255); // Yellow: area too small or too large
    }
    else if (!correctAspectRatio)
    {
      color = cv::Scalar(255, 0, 255); // Purple: bad aspect ratio
    }

    // Draw contour with selected color
    // cv::drawContours(img, std::vector<std::vector<cv::Point>>{contour}, -1, color, 2);

    if (correctArea && correctAspectRatio)
    {
      if (boundingBox.y > closestY)
      {
        closestY = boundingBox.y;
        closestCenter = cv::Point2f(boundingBox.x + boundingBox.width / 2.0f,
                                    boundingBox.y + boundingBox.height / 2.0f);
      }

      cv::drawContours(img, std::vector<std::vector<cv::Point>>{contour}, -1, contourColor, 2);

      // Prepare the text to display
      std::ostringstream text;
      text << "x: " << boundingBox.x << ", ";
      text << "y: " << boundingBox.y << ", ";
      text << "Area: " << area << ", ";
      text << "Aspect Ratio: " << aspectRatio << ", ";

      // Calculate the position for the text (top-left corner of the bounding box)
      cv::Point textPosition(boundingBox.x, boundingBox.y - 10);

      // Put the text on the image
      cv::putText(img, text.str(), textPosition, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
    }
  }
  return closestCenter;
}

int32_t main(int32_t argc, char **argv)
{
  int32_t retCode{1};
  auto cmd = cluon::getCommandlineArguments(argc, argv);
  bool record{false};
  float speed = 0.0f;
  enum State { FORWARD, TURN_LEFT, TURN_RIGHT, STOP };
  State currentState = FORWARD;

  float front_old = 0.0f;
  float rear_old = 0.0f;
  float left_old = 0.0f;
  float right_old = 0.0f;
  //float delt = 0.0f;

  if ((0 == cmd.count("cid")) || (0 == cmd.count("name")) ||
      (0 == cmd.count("width")) || (0 == cmd.count("height")))
  {
    std::cout << argv[0]
              << " attaches to a shared memory area containing an ARGB image." << std::endl;
    std::cout << "Usage:   " << argv[0] << " "
              << "--cid=<OD4 session> --name=<name of shared memory area> "
                 "--width=<width of the video> --height=<height of the video> "
                 "[--verbose] [--record] [--nogui]"
              << std::endl;
    std::cout << "Example: " << argv[0] << " "
              << "--cid=112 --name=img.argb --width=640 --height=480 --verbose --record"
              << std::endl;
  }
  else
  {
    record = (cmd.count("record") != 0);
    bool const verbose{cmd.count("verbose") != 0};
    bool const nogui{cmd.count("nogui") != 0};
    if (cmd.count("speed")) {
      try {
        speed = std::stof(cmd["speed"]);
        printf("Speed set to: %f\n", speed);
      } catch (...) {
        std::cerr << "Invalid value for --speed. Using default value: " << speed << std::endl;
      }
    }

    std::string const name{cmd["name"]};
    uint32_t const width{static_cast<uint32_t>(std::stoi(cmd["width"]))};
    uint32_t const height{static_cast<uint32_t>(std::stoi(cmd["height"]))};

    std::unique_ptr<cluon::SharedMemory> sharedMemory{new cluon::SharedMemory{name}};
    if (sharedMemory && sharedMemory->valid())
    {
      std::clog << argv[0] << ": Attached to shared memory '" << sharedMemory->name()
                << "' (" << sharedMemory->size() << " bytes)." << std::endl;

      cluon::OD4Session od4{static_cast<uint16_t>(std::stoi(cmd["cid"]))};
  
      std::mutex distancesMutex;
      float front{0}, rear{0}, left_front{0}, left_rear{0}, right_front{0}, right_rear{0}, front_us{0}, rear_us{0};
      auto onDistance = [&distancesMutex, &front, &rear, &left_front, &left_rear, &right_front, &right_rear, &front_us, &rear_us](cluon::data::Envelope &&env)
      {
        auto senderStamp = env.senderStamp();
        opendlv::proxy::DistanceReading dr = cluon::extractMessage<opendlv::proxy::DistanceReading>(std::move(env));
        std::lock_guard<std::mutex> lck(distancesMutex);
        switch (senderStamp)
        {
        case 0:
          front = dr.distance();
          break;
        case 2:
          rear = dr.distance();
          break;
        case 1:
          left_front = dr.distance();
          break;
        case 3:
          right_front = dr.distance();
          break;
        case 4:
          left_rear = dr.distance();
          break;
        case 5:
          right_rear = dr.distance();
          break;
        case 6:
          front_us = dr.distance();
          break;
        case 7:
          rear_us = dr.distance();
          break;

        }
      };
      od4.dataTrigger(opendlv::proxy::DistanceReading::ID(), onDistance);

      cv::VideoWriter videoWriter, videoWriter2;
      std::string outputFilename = "recording.avi";
      std::string outputFilename2 = "recording2.avi";
      int codec = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
      double fps = 30.0;

      if (record)
      {
        videoWriter.open(outputFilename, codec, fps, cv::Size(width, height), true);
        videoWriter2.open(outputFilename2, codec, fps, cv::Size(width, height / 2), true);
        if (!videoWriter.isOpened() || !videoWriter2.isOpened())
        {
          std::cerr << "Could not open output video files." << std::endl;
          return 1;
        }
      }

      int window_width = 480;
      int window_height = 360;
      
      cv::Mat erode;
      cv::Mat dilate;
      //uint32_t iterationsBlueDilate = 3;
      // uint32_t iterationsBlueErode = 5;
      //uint32_t iterationsYellowErode = 3;
      float leftWheel = 0.0f;
      float rightWheel = 0.0f;
      //auto now = std::chrono::steady_clock::now();

      while (od4.isRunning())
      {
        cv::Mat img, imgLowerHalf;
        sharedMemory->wait();
        sharedMemory->lock();
        {
          cv::Mat wrapped(height, width, CV_8UC3, sharedMemory->data());
          img = wrapped.clone();
          imgLowerHalf = img(cv::Rect(0, height / 2, width, height / 2)).clone();
        }
        sharedMemory->unlock();

        if (record)
          videoWriter.write(img);
          
        {
          std::lock_guard<std::mutex> lck(distancesMutex);
          // Use the distances from the sensors
          
          std::cout << "Distances: front = " << front << ", left_front = " << left_front
                    << ", right_front = " << right_front
                    << ", front_us = " << front_us <<  std::endl;

          // std::cout << "front = " << front << ", rear = " << rear
          //           << ", left_front = " << left_front << ", left_rear = " << left_rear
          //           << ", right_front = " << right_front << ", right_rear = " << right_rear
          //           << ", front_us = " << front_us << ", rear_us = " << rear_us << std::endl;
        }

        if (record)
          videoWriter2.write(imgLowerHalf);

        if (verbose && !nogui)
        {
          cv::namedWindow(sharedMemory->name().c_str(), cv::WINDOW_NORMAL);
          cv::resizeWindow(sharedMemory->name().c_str(), window_width, window_height);
          cv::imshow(sharedMemory->name().c_str(), img);
          cv::waitKey(1);
        }
        float WALL_DIST = 0.31f;
        float front_us_threshold = 1.0f; // Threshold for front ultrasonic sensor

        if(front >= front_old){
            front = 0.0f;
        }
        if(rear >= rear_old){
            rear = 0.0f;
            
        }
        if(left_front >= left_old){
            left_front = 0.0f;
        }
        if(right_front >= right_old){
            right_front = 0.0f;
        }
        

        switch (currentState) {
          case FORWARD:{
            if (front_us < front_us_threshold) {
                // Wall ahead, can't go forward!
                currentState = TURN_RIGHT;
               

            } else if (left_front > WALL_DIST && right_front >= WALL_DIST) {
                // No wall on left
                currentState = TURN_LEFT;
         
            } else {
                // Wall on left, path ahead is clear: keep moving forward
                leftWheel = speed;
                rightWheel = speed;
            }
            break;
          }

        case TURN_LEFT:{
            leftWheel = -speed * 0.5f;
            rightWheel = speed * 0.5f;
            std::cout << "Turning left" << std::endl;
            if (front_us > front_us_threshold) {
              // Wall ahead, can't turn left!
              currentState = STOP;

              currentState = FORWARD;
            }
            // After turn is done (timer or angle reached):
            //currentState = FORWARD;
            break;
            }

        case TURN_RIGHT:{
            leftWheel = speed * 0.5f;
            rightWheel = -speed * 0.5f;
            std::cout << "Turning right" << std::endl;
            if (front_us > front_us_threshold) {
              // Wall ahead, can't turn right!
              currentState = STOP;

              currentState = FORWARD;
            }
            // After turn is done:
            //currentState = FORWARD;
            break;
            }

        case STOP:{
            leftWheel = 0.0f;
            rightWheel = 0.0f;
            std::cout << "Stopping" << std::endl;
            break;
            }
        }
        
        opendlv::proxy::PedalPositionRequest leftPedal, rightPedal;
        leftPedal.position(leftWheel);
        rightPedal.position(rightWheel);
        od4.send(leftPedal, cluon::time::now(),0);
        od4.send(rightPedal, cluon::time::now(),1);
        
        ////////////////////////////////////////////////////////////////
        // Example for creating and sending a message to other microservices;
        // can be removed when not needed.
        opendlv::proxy::AngleReading ar;
        ar.angle(123.45f);
        od4.send(ar);

        ////////////////////////////////////////////////////////////////
        // Steering and acceleration/decelration.
        //
        // Uncomment the following lines to steer; range: +38deg (left) ..
        // -38deg (right). Value groundSteeringRequest.groundSteering must be
        // given in radians (DEG/180. * PI).
        // opendlv::proxy::GroundSteeringRequest gsr;
        // gsr.groundSteering(0);
        // od4.send(gsr);

        // Uncomment the following lines to accelerate/decelerate; range: +0.25
        // (forward) .. -1.0 (backwards). Be careful!
        // opendlv::proxy::PedalPositionRequest ppr;
        // ppr.position(0);
        // od4.send(ppr);
        std::cout << "Left Wheel: " << leftWheel << ", Right Wheel: " << rightWheel << std::endl; 
        front_old = front;
        rear_old = rear;
        left_old = left_front;
        right_old = right_front;
      }
    }
    retCode = 0;
  }
  return retCode;
}
