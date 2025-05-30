// [Unchanged headers and includes]
#include <cstdint>
#include <iostream>
#include <string.h>
#include <thread>
#include <cmath>
#include <memory>
#include <mutex>
#include <chrono>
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
   // Get start time as microseconds since epoch
  uint64_t startTime = cluon::time::toMicroseconds(cluon::time::now());


  int32_t retCode{1};
  auto cmd = cluon::getCommandlineArguments(argc, argv);
  bool record{false};
  float speed = 0.0f;
  float delt = 0.0f;
  int returnTime = 60;
  int celebrationTime = 0;
  //bool goToBlue = false;
  float WALL_DIST = 0.25f;
  float left_prev;
  float right_prev;
  int forward_time = 0;
  int turn_time = 0;
  
  enum State {FORWARD, TURN_RIGHT, TURN_LEFT, TURN_AROUND, STOP, GO_TO_GREEN, ARRIVAL, GO_TO_BLUE};
  State currentState = FORWARD;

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
      float front{0}, rear{0}, left_front{0}, right_front{0}, front_us{0};
      auto onDistance = [&distancesMutex, &front, &rear, &left_front, &right_front, &front_us](cluon::data::Envelope &&env)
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
        case 1: // left infrared
          left_front = dr.distance();
          break;
        case 3: // right infrared
          right_front = dr.distance();
          break;
        case 6: // forward ultra sonic
          front_us = dr.distance();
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
      
     
      float leftWheel = 0.0f;
      float rightWheel = 0.0f;
  

      while (od4.isRunning())
      {
      	cv::Mat img;
        // Current time in microseconds
        uint64_t currentTime = cluon::time::toMicroseconds(cluon::time::now());
        // Calculate elapsed microseconds and convert to seconds
        double elapsedSecondsFloat = static_cast<double>(currentTime - startTime) / 1e6;
	      int elapsedSeconds = static_cast<int>(std::floor(elapsedSecondsFloat));
        std::cout << "Elapsed time: " << elapsedSeconds << " seconds" << std::endl;

        sharedMemory->wait();
        sharedMemory->lock();
        {
          cv::Mat wrapped(height, width, CV_8UC3, sharedMemory->data());
          img = wrapped.clone();
        }
        sharedMemory->unlock();

        if (record)
          videoWriter.write(img);
	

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
	
        cv::Point2f bluePoint;
        cv::Point2f greenPoint;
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
        greenPoint = targetPoint;
          if (blueSeen) // detect blue
        {
          targetPoint = cv::Point2f(blueCenter.x, blueCenter.y);
          cv::circle(img, targetPoint, 5, cv::Scalar(0, 0, 255), -1);
          cv::putText(img, "Target Point", targetPoint + cv::Point2f(10, -10), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
          
        }
        bluePoint = targetPoint;

        //aimPoint = targetPoint;
      	
        // print left and right wheel values
        std::cout << "Left Wheel: " << leftWheel << ", Right Wheel: " << rightWheel << std::endl;

         if (!nogui)
        {
          cv::Point2f arrowStart(img.cols / 2.0f, img.rows);
          cv::Point2f arrowEnd = arrowStart;    
          cv::putText(img, std::string("Blue Seen: ") + (blueSeen ? "true" : "false"), cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
          cv::putText(img, std::string("Green Seen: ") + (greenSeen ? "true" : "false"), cv::Point(10, 70), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
          std::ostringstream aimText;
          //aimText << "Aim X: " << aimPoint.x << ", Y: " << aimPoint.y;
          cv::putText(img, aimText.str(), cv::Point(10, 90), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);
          
          if (leftWheel < 0.0f && rightWheel < 0.0f)
          {
            cv::putText(img, "Reverse", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
            arrowEnd = arrowStart;
          }
          else if (leftWheel > rightWheel)
          {
            arrowEnd = arrowStart + cv::Point2f(50, -100);
          }
          else if (rightWheel > leftWheel)
          {
            arrowEnd = arrowStart + cv::Point2f(-50, -100);
          }
          else
          {
            arrowEnd = arrowStart + cv::Point2f(0, -100);
          }

          cv::arrowedLine(img, arrowStart, arrowEnd, cv::Scalar(255, 0, 0), 3, cv::LINE_AA, 0, 0.2);
          cv::putText(img, "Steering", arrowEnd + cv::Point2f(10, 0), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 2);
        }
        if (record)
          videoWriter2.write(img);

        if (verbose && !nogui)
        {
          cv::namedWindow(sharedMemory->name().c_str(), cv::WINDOW_NORMAL);
          cv::resizeWindow(sharedMemory->name().c_str(), window_width, window_height);
          cv::imshow(sharedMemory->name().c_str(), img);
          cv::waitKey(1);
        }


        float front_us_threshold = 0.35f;	
        opendlv::proxy::PedalPositionRequest leftPedal, rightPedal;
        
        if (left_front >= left_prev) left_front = 0.5f;
        if (right_front >= right_prev) right_front = 0.5f;

        // if (goToBlue) {
        //   std::cout << "Go Home Go Home" << std::endl;
        // }
	
        switch (currentState) {
          
          case GO_TO_BLUE: {
            std::cout << "State: GO_TO_BLUE" << std::endl;
            if(!blueSeen){
              currentState = FORWARD;
              std::cout << "Blue target not found, continuing search." << std::endl;
              break;
            }

            float kp = 1.0f;
            float kd = 0.5f;
            float ex = ((float(img.cols))/2.0f - float(bluePoint.x));
            float ey = ((float(img.rows)) - float(bluePoint.y));
            float delt_o = delt;
            float delt_n = (   float(ex)   /   float(ey)   );

            delt = delt_n * kp - (delt_n - delt_o) * kd;
            if (delt >= 1.0) delt = 1.0;
            
            rightWheel = speed*(0.5f + delt * 0.2f);
            leftWheel = speed*(0.5f - delt * 0.2f);
                  

            if (front_us < front_us_threshold) {
              currentState = TURN_RIGHT;
              std::cout << "Wall detected by front ultrasonic sensor." << std::endl;
            } else if (left_front < WALL_DIST) {
              currentState = TURN_RIGHT;
              std::cout << "Wall detected on left side." << std::endl;
            } else if (right_front < WALL_DIST) {
              currentState = TURN_LEFT;
              std::cout << "Wall detected on right side." << std::endl;
            }

            if (bluePoint.y > (img.rows * 5) / 6) {
              startTime = currentTime; // Reset start time when target is reached
              currentState = ARRIVAL;
              std::cout << "Target reached, celebrating." << std::endl;
            } else {
              std::cout << "Going to blue." << std::endl;
            }
            break;
          }
          case GO_TO_GREEN: {
            std::cout << "State: GO_TO_GREEN" << std::endl;
              if (elapsedSeconds >= returnTime) {
                
                currentState = GO_TO_BLUE; 
                std::cout << "Going to blue." << std::endl;
              
              }
            if (!greenSeen) {
              currentState = FORWARD;
              std::cout << "Green target not found, continuing search." << std::endl;
              break;
            }
            float kp = 1.0f;
            float kd = 0.5f;
            float ex = ((float(img.cols))/2.0f - float(greenPoint.x));
            float ey = ((float(img.rows)) - float(greenPoint.y));
            float delt_o = delt;
            float delt_n = (   float(ex)   /   float(ey)   );

            delt = delt_n * kp - (delt_n - delt_o) * kd;
            if (delt >= 1.0) delt = 1.0;
            
            rightWheel = speed*(0.5f + delt * 0.2f);
            leftWheel = speed*(0.5f - delt * 0.2f);
                  
            if (front_us < front_us_threshold) {
              currentState = TURN_RIGHT;
              std::cout << "Wall detected by front ultrasonic sensor." << std::endl;
            } else if (left_front < WALL_DIST) {
              currentState = TURN_RIGHT;
              std::cout << "Wall detected on left side." << std::endl;
            } else if (right_front < WALL_DIST) {
              currentState = TURN_LEFT;
              std::cout << "Wall detected on right side." << std::endl;
            }
            // Check if the green target is reached
          
              
              if (greenPoint.y > (img.rows *5) / 6) {
                currentState = ARRIVAL;
                std::cout << "Target reached, celebrating." << std::endl;
              }
         
            break;
          }


          
          case ARRIVAL: {
             std::cout << "State: ARRIVAL" << std::endl;
            std::cout << celebrationTime << std::endl;
            std::cout << "Celebrating!" << std::endl;
            if (celebrationTime <= 10) {
              leftWheel = speed * 0.5f;
              rightWheel = speed * -0.5f;
              celebrationTime++;
              std::cout << "left" << std::endl;
              std::cout << "Celebrating!" << std::endl;
            }
            
            else if (celebrationTime <= 20) {
              leftWheel = speed * -0.5f;
              rightWheel = speed * 0.5f;
              celebrationTime++;
              std::cout << "right" << std::endl;
              std::cout << "Celebrating!" << std::endl;
            }
            else {
              celebrationTime = 0;
              currentState = FORWARD;
              std::cout << "Going Forward" << std::endl;
            }
            break;
          }

          case FORWARD: {
              std::cout << "State: FORWARD" << std::endl;

              // Default forward movement
              leftWheel = speed * 0.5f;
              rightWheel = speed * 0.5f;
              
              if(forward_time > 10) {
                  currentState = TURN_AROUND;
                  forward_time = 0;
                  std::cout << "Turning around after 10 seconds." << std::endl;
                  break;
              }
              forward_time++;

              // Obstacle avoidance
              if (front_us < front_us_threshold) {
                  currentState = TURN_RIGHT;
                  break;
              }
              if (left_front < WALL_DIST) {
                  currentState = TURN_RIGHT;
                  std::cout << "Obstacle on left." << std::endl;
                  break;
              }
              if (right_front < WALL_DIST) {
                  currentState = TURN_LEFT;
                  std::cout << "Obstacle on right." << std::endl;
                  break;
              }

              // Time check for returning to base
              if (elapsedSeconds >= returnTime) {
                  currentState = GO_TO_BLUE;
                  std::cout << "Time threshold reached. Returning to base." << std::endl;
                  break;
              }

              // Green target detected
              if (greenSeen) {
                  currentState = GO_TO_GREEN;
                  std::cout << "Green target seen. Switching to GO_TO_GREEN." << std::endl;
                  break;
              }

              break; // Stay in FORWARD otherwise
          }
          case TURN_AROUND: {
            std::cout << "State: TURN_AROUND" << std::endl;
            if (turn_time < 10){
            leftWheel = speed * -0.25f;
            rightWheel = speed * 0.25f;
            std::cout << "Turning Around" << std::endl;
            } else if(blueSeen && elapsedSeconds >= returnTime) {
              currentState = GO_TO_BLUE;
              std::cout << "Turning Around Done, Going to Blue" << std::endl;
              turn_time = 0;
              break;


            } else if(greenSeen && elapsedSeconds < returnTime) {
              currentState = GO_TO_GREEN;
              std::cout << "Turning Around Done, Going to Green" << std::endl;
              turn_time = 0;
              break;

            }else {
              turn_time = 0;
              currentState = FORWARD;
              std::cout << "Turning Around Done" << std::endl;
              break;
            }
            turn_time++;
            break;
          }

          
          case TURN_RIGHT: {
            std::cout << "State: TURN_RIGHT" << std::endl;
            leftWheel = speed * 0.2f;
            rightWheel = speed * -0.2f;
            //std::cout << "Turning Right" << std::endl;

            if (front_us > front_us_threshold && elapsedSeconds >= returnTime) {
              currentState = GO_TO_BLUE;
              std::cout << "Turning Right Done, Going to Blue" << std::endl;
            }
            else if (front_us > front_us_threshold && elapsedSeconds < returnTime) {
              currentState = GO_TO_GREEN;
              std::cout << "Turning Right Done, Going to Green" << std::endl;
            }
            else if (front_us > front_us_threshold) {
              currentState = FORWARD;
              std::cout << "Turning Right Done, Going Forward" << std::endl;
            }
            break;
          }
          
          case TURN_LEFT: {
            std::cout << "State: TURN_LEFT" << std::endl;
            leftWheel = speed * -0.2f;
            rightWheel = speed * 0.2f;
            //std::cout << "Turning Left" << std::endl;
            
            
            if (front_us > front_us_threshold && elapsedSeconds >= returnTime) {
              currentState = GO_TO_BLUE;
              std::cout << "Turning Right Done, Going to Blue" << std::endl;
            }
            else if (front_us > front_us_threshold && elapsedSeconds < returnTime) {
              currentState = GO_TO_GREEN;
              std::cout << "Turning Right Done, Going to Green" << std::endl;
            }
            else if (front_us > front_us_threshold) {
              currentState = FORWARD;
              std::cout << "Turning Right Done, Going Forward" << std::endl;
            }
            break;
            break;
          }
          case STOP: {
            leftWheel = 0.0f;
            rightWheel = 0.0f;
            std::cout << "Stopping" << std::endl;
            break;
          }
        
        }
        
        std::cout << "currentState = " << currentState << std::endl;
        
        // Send the steering and acceleration/deceleration commands.
        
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
        
        left_prev = left_front;
        right_prev = right_front;
      }
    }
    retCode = 0;
  }
  return retCode;
}
