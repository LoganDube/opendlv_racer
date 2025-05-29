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

  float memory[10000][3];
  int32_t memoryI = 0;
  //bool STOPPED = false;
  int celebrationTime = 0;
  int returnTime = 15;
  //int previousframeTime = 0;

  //uint64_t frameTime = 0; //(in microseconds);
  //uint64_t frameLength = 300000;

  int32_t retCode{1};
  auto cmd = cluon::getCommandlineArguments(argc, argv);
  bool record{false};
  float speed = 0.0f;
  float delt = 0.0f;
  
  enum State {FORWARD, TURN_RIGHT, STOP, TARGET_FOUND, ARRIVAL, GO_TO_BLUE};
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
      float front{0}, rear{0}, left{0}, right{0}, front_us{0};
      auto onDistance = [&distancesMutex, &front, &rear, &left, &right, &front_us](cluon::data::Envelope &&env)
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
          left = dr.distance();
          break;
        case 3:
          right = dr.distance();
          break;
        case 6:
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
        uint64_t currentTime = cluon::time::toMicroseconds(cluon::time::now());
        // Current time in microseconds
        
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

        aimPoint = targetPoint;
      	
        // print left and right wheel values
        //std::cout << "Left Wheel: " << leftWheel << ", Right Wheel: " << rightWheel << std::endl;

         if (!nogui)
        {
          cv::Point2f arrowStart(img.cols / 2.0f, img.rows);
          cv::Point2f arrowEnd = arrowStart;    
          cv::putText(img, std::string("Blue Seen: ") + (blueSeen ? "true" : "false"), cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
          cv::putText(img, std::string("Green Seen: ") + (greenSeen ? "true" : "false"), cv::Point(10, 70), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
          std::ostringstream aimText;
          aimText << "Aim X: " << aimPoint.x << ", Y: " << aimPoint.y;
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

	// float WALL_DIST = 0.31f;
	float front_us_threshold = 1.0f;	
	opendlv::proxy::PedalPositionRequest leftPedal, rightPedal;
	
	switch (currentState) {
	  case TARGET_FOUND: {
      if  (elapsedSeconds >= returnTime) {
	  	 	currentState = GO_TO_BLUE;
	  	 	break;
	  	}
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
            	currentState = ARRIVAL;
            }
            
	    break;
	  }
	  
	  case ARRIVAL: {
        if  (elapsedSeconds >= returnTime) {
          currentState = GO_TO_BLUE;
          break;
        }
	  	  // Rotate left
		    if (celebrationTime <= 50){
        leftWheel = 0.5f;
		    rightWheel = -0.5f;
        std::cout << "left" << std::endl;
        celebrationTime++;
        }
        else if (celebrationTime <= 100){
          leftWheel = -0.5f;
          rightWheel = 0.5f;
          std::cout << "right" << std::endl;
          celebrationTime++;
        }
        else {
          celebrationTime = 0;
          currentState = FORWARD;
          break;
        }
 
		    //std::cout << "forward" << std::endl;
		   // currentState = FORWARD;
	 	    
		    break;
	  }
	
	  case FORWARD: {
	  	if  (elapsedSeconds >= returnTime) {
	  	 	currentState = GO_TO_BLUE;
	  	 	break;
	  	}
	  	else if (front_us < front_us_threshold) {
	  		currentState = TURN_RIGHT;
	  	}
	  	else if (greenSeen) {
	  	    currentState = TARGET_FOUND;
	  	    break;
	  	}
	  	    
	  	else {
	  	 leftWheel = speed;
	  	 rightWheel = speed;
	  	}
	  break;
	  }
	  case TURN_RIGHT: {
	  	leftWheel = speed * 0.5f;
	  	rightWheel = speed * -0.5f;
	  	std::cout << "Turning Right" << std::endl;
	  	if (front_us > front_us_threshold) {
	  		currentState = FORWARD;
	  	}
	  	break;
	  }
	  case GO_TO_BLUE: {

      while (memoryI >= 0)
      {
        //std::cout << "MemoryI: " << memoryI << std::endl;
        leftWheel = -memory[memoryI][0];
        rightWheel = -memory[memoryI][1];
        std::cout << "Backward Left:" << memory[memoryI][0] << " Right:" << memory[memoryI][1] << "Indicies:" << memoryI << std::endl;

        leftPedal.position(leftWheel);
        rightPedal.position(rightWheel);
        
        od4.send(leftPedal, cluon::time::now(),0);
        od4.send(rightPedal, cluon::time::now(),1);
        //sleep
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(memory[memoryI+1][2]/1000)));
        memoryI--;

        }
      
      //for(int j = memoryI; j >= 0; j--){
      //std::cout << "BEEp BEEP beEP" << std::endl;
      //if(!STOPPED){
      rightWheel = 0.0f;
      leftWheel = 0.0f;
      leftPedal.position(leftWheel);
      rightPedal.position(rightWheel);
      
      od4.send(leftPedal, cluon::time::now(),0);
      od4.send(rightPedal, cluon::time::now(),1);
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        //STOPPED = true;
      //}

     

      //std::this_thread::sleep_for (std::chrono::milliseconds(static_cast<int>(memory[memoryI][2]/1000)));
      //chrono::sleep_for((memory[memoryI][2])/1000);
      
      if ((memoryI) < 0){
        std::memset(memory, 0, sizeof(memory));
        std::cout << "END OF BACKTRACK " << std::endl;
        //elapsedSeconds = 0;
        startTime = currentTime;
        currentState = FORWARD;
        memoryI = 0;
        //STOPPED = false;
      }
	  	
      
      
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
        
        
        if (currentState != GO_TO_BLUE){
         
        memory[memoryI][0] = (leftWheel);
        memory[memoryI][1] = (rightWheel);
       // memory[memoryI][2] = currentTime - previousframeTime;
        //std::cout << memory[memoryI][2] << "FUCKER" << currentTime << " " << previousframeTime << std::endl;
        if(currentState != GO_TO_BLUE){
          std::cout << "Record Left:" << memory[memoryI][0] << " Right:" << memory[memoryI][1] << "Indicies:"  << memoryI << std::endl;
        }
        ///previousframeTime = currentTime;
        
        memoryI++;
        }
        /*while(frameTime > currentTime){
          currentTime = cluon::time::toMicroseconds(cluon::time::now());
          //std::cout << "currentTime: " << currentTime << std::endl;
        }
        frameTime = currentTime + frameLength;
*/
        if (memoryI == 0) {
          memoryI = 0;
          memory[memoryI][2] = currentTime - startTime;
          std::cout << "Start Time: " << startTime << " Current Time: " << currentTime << std::endl;
        }
        else {
          memory[memoryI][2] = currentTime - memory[memoryI-1][2];
        }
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
      }
    }
    retCode = 0;
  }
  return retCode;
}
