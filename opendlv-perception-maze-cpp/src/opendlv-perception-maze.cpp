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



cv::Point2f filterContours(const std::vector<std::vector<cv::Point>> &contours, cv::Mat &img, const cv::Scalar &contourColor)
{
  cv::Point2f closestCenter(-1, -1);

  double area;
  cv::Rect boundingBox;

  for (const auto &contour : contours)
  {
    area = cv::contourArea(contour);
    // Draw contour with selected color
    cv::drawContours(img, std::vector<std::vector<cv::Point>>{contour}, -1, contourColor);


    boundingBox = cv::boundingRect(contour);
    
    
    std::vector<cv::Point> approx;
	cv::approxPolyDP(contour, approx, 0.04 * cv::arcLength(contour, true), true);

    cv::Scalar color;

	closestCenter = cv::Point2f(boundingBox.x + boundingBox.width / 2.0f,
                                    boundingBox.y);

      // Prepare the text to display
      std::ostringstream text;
      text << "x: " << boundingBox.x << ", ";
      text << "y: " << boundingBox.y << ", ";
      text << "Area: " << area << ", ";

      // Calculate the position for the text (top-left corner of the bounding box)
      cv::Point textPosition(boundingBox.x, boundingBox.y - 10);

      // Put the text on the image
      cv::putText(img, text.str(), textPosition, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
    
  }
  return closestCenter;
}

int32_t main(int32_t argc, char **argv)
{
  int32_t retCode{1};
  auto cmd = cluon::getCommandlineArguments(argc, argv);
  bool record{false};
  float speed = 0.0f;
  enum State {FORWARD, TURN_LEFT, TURN_RIGHT, TARGET_FOUND, STOP }; // ARRIVAL
  State currentState = FORWARD;

  float front_old = 0.0f;
  float rear_old = 0.0f;
  float left_old = 0.0f;
  float right_old = 0.0f;
  float delt = 0.0f;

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
          
          std::cout << "front_us = " << front_us << ", left_front = " << left_front
                    << ", right_front = " << right_front
                    << ", front = " << front <<  std::endl;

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

        cv::Mat hsvBlue, blueSquare, hsvGreen, greenSquare;
        cv::cvtColor(img, hsvBlue, cv::COLOR_BGR2HSV);
        // for real life
        // cv::inRange(hsvBlue, cv::Scalar(65, 56, 0), cv::Scalar(166, 255, 125), blueSquare);
      
        // for simulation
        cv::inRange(hsvBlue, cv::Scalar(105, 103, 43), cv::Scalar(128, 255, 255), blueSquare);

        if (!nogui)
        {
          cv::namedWindow("Blue", cv::WINDOW_NORMAL);
          cv::resizeWindow("Blue", window_width, window_height);
          cv::imshow("Blue", blueSquare);
        }

        cv::cvtColor(img, hsvGreen, cv::COLOR_BGR2HSV);
        // for real life
        // cv::inRange(hsvGreen, cv::Scalar(18, 125, 13), cv::Scalar(62, 255, 220), greenSquare);

        // for simulation
        cv::inRange(hsvGreen, cv::Scalar(27, 218, 29), cv::Scalar(43, 255, 255), greenSquare);
        
        if (!nogui)
        {
          cv::namedWindow("Green", cv::WINDOW_NORMAL);
          cv::resizeWindow("Green", window_width, window_height);
          cv::imshow("Green", greenSquare);
        }

        std::vector<std::vector<cv::Point>> greenContours, blueContours;
        cv::findContours(greenSquare, greenContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::findContours(blueSquare, blueContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        cv::Point2f blueCenter = filterContours(blueContours, img, cv::Scalar(0, 0, 255));
        cv::Point2f greenCenter = filterContours(greenContours, img, cv::Scalar(0, 0, 255));

        cv::Point2f aimPoint;
	      cv::Point2f targetPoint;
	
        {
          std::lock_guard<std::mutex> lck(distancesMutex);
          //std::cout << "front = " << front << ", front_us = " << front_us
                    //<< ", left_front = " << left << ", right_front = " << right << std::endl;
        }
        // Aim Point Model

        constexpr float EPSILON = 1e-3f;
        bool blueSeen = (std::abs(blueCenter.x + 1.0f) > EPSILON);
        bool greenSeen = (std::abs(greenCenter.x + 1.0f) > EPSILON);


        if (greenSeen) // detect green
        {
          targetPoint = cv::Point2f(greenCenter.x, greenCenter.y);
          cv::circle(img, targetPoint, 5, cv::Scalar(0, 0, 255), -1);
          cv::putText(img, "Target Point", targetPoint + cv::Point2f(10, -10), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
        }
        
          if (blueSeen) // detect green
        {
          targetPoint = cv::Point2f(blueCenter.x, blueCenter.y);
          cv::circle(img, targetPoint, 5, cv::Scalar(0, 0, 255), -1);
          cv::putText(img, "Target Point", targetPoint + cv::Point2f(10, -10), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
        }

        aimPoint = targetPoint;
      	
        float WALL_DIST = 0.3f;
        float front_us_threshold = 0.5f; // Threshold for front ultrasonic sensor

        if(front >= front_old){
            front = 0.5f;
        }
        if(rear >= rear_old){
            rear = 0.5f;
            
        }
        if(left_front >= left_old){
            left_front = 0.5f;
        }
        if(right_front >= right_old){
            right_front = 0.5f;
        }
        

        switch (currentState) {
          case TARGET_FOUND: {
              if (blueSeen) {
                  std::cout << "Blue target found at: " << blueCenter << std::endl;
        
                  float kp = 1.0f;
                  float kd = 0.5f;
                  float ex = ((float(img.cols))/2.0f - float(aimPoint.x));
                  float ey = ((float(img.rows)) - float(aimPoint.y));
                  float delt_o = delt;
                  float delt_n = (   float(ex)   /   float(ey)   );

                  delt = delt_n * kp - (delt_n - delt_o) * kd;
                  if (delt >= 1.0) delt = 1.0;
                  
                  rightWheel = speed*(0.5f + delt * 0.2f);
                  leftWheel = speed*(0.5f - delt * 0.2f);
                  
                  if (targetPoint.y > (img.rows *5) / 6) {
                  currentState = STOP;
                  std::cout << "Target reached, stopping." << std::endl;
                  } 
                  
                  if(front_us <= front_us_threshold){
                  // If the front ultrasonic sensor detects a wall, stop
                    std::cout << "Wall detected by front ultrasonic sensor." << std::endl;
                    currentState = STOP;
                    std::cout << "Turning left" << std::endl;
                    currentState = TURN_LEFT;
                  } else if (left_front < WALL_DIST){
                    std::cout << "Wall detected on the left side." << std::endl;
                    // If the left front sensor detects a wall, turn right
                    currentState = TURN_RIGHT;
                  } else if (right_front < WALL_DIST){
                    std::cout << "Wall detected on the right side." << std::endl;
                    // If the right front sensor detects a wall, turn left
                    currentState = TURN_LEFT;
                  }
              } else {
                std::cout << "Blue target not found, continuing search." << std::endl;
                currentState = FORWARD; // Continue searching for blue target
              }

              break;
            }
        case FORWARD:{
            leftWheel = speed * 0.5f;
            rightWheel = speed * 0.5f;
            std::cout << "Moving forward" << std::endl;
            
            if (blueSeen){
              currentState = TARGET_FOUND;
            } else if(front_us <= front_us_threshold){
              // If the front ultrasonic sensor detects a wall, stop
              std::cout << "Wall detected by front ultrasonic sensor." << std::endl;
              currentState = STOP;
              std::cout << "Turning left" << std::endl;
              currentState = TURN_LEFT;
            } else if (left_front < WALL_DIST){
              std::cout << "Wall detected on the left side." << std::endl;
              // If the left front sensor detects a wall, turn right
              currentState = TURN_RIGHT;
            } else if (right_front < WALL_DIST){
              std::cout << "Wall detected on the right side." << std::endl;
              // If the right front sensor detects a wall, turn left
              currentState = TURN_LEFT;
            }
            break;
            }

        case TURN_LEFT:{
            leftWheel = -speed * 0.25f;
            rightWheel = speed * 0.25f;
            std::cout << "Turning left" << std::endl;
            if (front_us > 0.8f) {
              // Wall ahead, can't turn left!
              currentState = STOP;

              currentState = FORWARD;
            }
            // After turn is done (timer or angle reached):
            //currentState = FORWARD;
            break;
            }

        case TURN_RIGHT:{
            leftWheel = speed * 0.25f;
            rightWheel = -speed * 0.25f;
            std::cout << "Turning right" << std::endl;
            if (front_us > 0.8f) {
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
