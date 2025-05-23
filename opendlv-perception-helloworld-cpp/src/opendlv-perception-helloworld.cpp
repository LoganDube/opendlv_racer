// [Unchanged headers and includes]
#include <cstdint>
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
      float front{0}, rear{0}, left{0}, right{0};
      auto onDistance = [&distancesMutex, &front, &rear, &left, &right](cluon::data::Envelope &&env)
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
      uint32_t iterationsBlueDilate = 3;
      // uint32_t iterationsBlueErode = 5;
      uint32_t iterationsYellowErode = 3;
      float leftWheel = 0.0f;
      float rightWheel = 0.0f;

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

        cv::Mat hsvBlue, hsvYellow, blueCones, yellowCones, hsvRed, redCones;
        cv::cvtColor(imgLowerHalf, hsvBlue, cv::COLOR_BGR2HSV);
        // for real life
        // cv::inRange(hsvBlue, cv::Scalar(65, 56, 0), cv::Scalar(166, 255, 125), blueCones);
      
        // for simulation
        cv::inRange(hsvBlue, cv::Scalar(105, 103, 43), cv::Scalar(128, 255, 255), blueCones);
        
	cv::dilate(blueCones, dilate, cv::Mat(), cv::Point(-1, -1), iterationsBlueDilate, 1, 1);
        // cv::erode(blueCones, erode, cv::Mat(), cv::Point(-1, -1), iterationsBlueErode, 1, 1);
// [0, 0, 43] - [0, 255, 255]

        if (!nogui)
        {
          cv::namedWindow("Blue Cones", cv::WINDOW_NORMAL);
          cv::resizeWindow("Blue Cones", window_width, window_height);
          cv::imshow("Blue Cones", blueCones);
        }

        cv::cvtColor(imgLowerHalf, hsvYellow, cv::COLOR_BGR2HSV);
        // for real life
        // cv::inRange(hsvYellow, cv::Scalar(18, 125, 13), cv::Scalar(62, 255, 220), yellowCones);

	// for simulation
	cv::inRange(hsvYellow, cv::Scalar(27, 218, 29), cv::Scalar(43, 255, 255), yellowCones);
        
        cv::erode(yellowCones, erode, cv::Mat(), cv::Point(-1, -1), iterationsYellowErode, 1, 1);
        
        if (!nogui)
        {
          cv::namedWindow("Yellow Cones", cv::WINDOW_NORMAL);
          cv::resizeWindow("Yellow Cones", window_width, window_height);
          cv::imshow("Yellow Cones", yellowCones);
        }

	cv::cvtColor(imgLowerHalf, hsvRed, cv::COLOR_BGR2HSV);
        // for real life
        // cv::inRange(hsvRed, cv::Scalar(0, 0, 43), cv::Scalar(0, 255, 255), redCones);
        
        // for simulation
        cv::inRange(hsvRed, cv::Scalar(0, 0, 43), cv::Scalar(0, 255, 255), redCones);

	if (!nogui)
        {
          cv::namedWindow("Red Cones", cv::WINDOW_NORMAL);
          cv::resizeWindow("Red Cones", window_width, window_height);
          cv::imshow("Red Cones", redCones);
        }


        std::vector<std::vector<cv::Point>> yellowContours, blueContours, redContours;
        cv::findContours(yellowCones, yellowContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::findContours(blueCones, blueContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

	cv::findContours(redCones, redContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        cv::Point2f blueCenter = filterContours(blueContours, imgLowerHalf, cv::Scalar(0, 0, 255));
        cv::Point2f yellowCenter = filterContours(yellowContours, imgLowerHalf, cv::Scalar(0, 255, 0));
        
        cv::Point2f redCenter = filterContours(redContours, imgLowerHalf, cv::Scalar(255, 0, 0));

        cv::Point2f aimPoint((blueCenter.x + yellowCenter.x) / 2, (blueCenter.y + yellowCenter.y) / 2);
        cv::circle(imgLowerHalf, aimPoint, 5, cv::Scalar(0, 0, 255), -1);
        cv::putText(imgLowerHalf, "Aim Point", aimPoint + cv::Point2f(10, -10), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);

        {
          std::lock_guard<std::mutex> lck(distancesMutex);
          //std::cout << "front = " << front << ", rear = " << rear
                    //<< ", left = " << left << ", right = " << right << std::endl;
        }
        // Aim Point Model

        constexpr float EPSILON = 1e-3f;
        bool blueSeen = (std::abs(blueCenter.x + 1.0f) > EPSILON);
        bool yellowSeen = (std::abs(yellowCenter.x + 1.0f) > EPSILON);
	bool redSeen = (std::abs(redCenter.x + 1.0f) > EPSILON);

	if (redSeen)
	{
	  // drive straight
	  rightWheel = speed * 0.7f;
	  leftWheel = speed * 0.7f;
	}

        else if (blueSeen && yellowSeen)
        {
          float centerX = width / 2.0f;
          if (blueCenter.x < aimPoint.x || yellowCenter.x > aimPoint.x) // aim point is outside of the cones
          {
            continue;
          }
          else// (abs(aimPoint.x) > centerX + 10) //TURN
          {
            float fucker = centerX;
            fucker ++;

            float kp = 1.0f;
            float kd = 0.5f;
            float ex = ((float(imgLowerHalf.cols))/2.0f - float(aimPoint.x));
            float ey = ((float(imgLowerHalf.rows)) - float(aimPoint.y));
            float delt_o = delt;
            float delt_n = (   float(ex)   /   float(ey)   );

            delt = delt_n * kp - (delt_n - delt_o) * kd;
            if (delt >= 1.0){
              delt = 1.0;
            }

            rightWheel = speed*(0.5f + delt * 0.2f);
            leftWheel = speed*(0.5f - delt * 0.2f);
          }
          /*
          else //STRAIGHT
          {
            delt = 0;
            rightWheel = speed * 0.7f;
            leftWheel = speed * 0.7f;
          }*/
        }
        else if (blueSeen && !yellowSeen)
        {
          leftWheel = speed * -0.3f;
          rightWheel = speed * 0.4f;
        }
        else if (!blueSeen && yellowSeen)
        {
          leftWheel = speed * 0.4f;
          rightWheel = speed * -0.3f;
        }
        else
        {
          leftWheel = speed * -0.4f;
          rightWheel = speed * -0.4f;
        }

        // Send the steering and acceleration/deceleration commands.
        opendlv::proxy::PedalPositionRequest leftPedal, rightPedal;
        leftPedal.position(leftWheel);
        rightPedal.position(rightWheel);
        od4.send(leftPedal, cluon::time::now(),0);
        od4.send(rightPedal, cluon::time::now(),1);

        // print left and right wheel values
        std::cout << "Left Wheel: " << leftWheel << ", Right Wheel: " << rightWheel << std::endl;

        if (!nogui)
        {
          cv::Point2f arrowStart(imgLowerHalf.cols / 2.0f, imgLowerHalf.rows); // bottom center
          cv::Point2f arrowEnd = arrowStart;    
          cv::putText(imgLowerHalf, std::string("Blue Seen: ") + (blueSeen ? "true" : "false"), cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
          cv::putText(imgLowerHalf, std::string("Yellow Seen: ") + (yellowSeen ? "true" : "false"), cv::Point(10, 70), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
          std::ostringstream aimText;
          aimText << "Aim X: " << aimPoint.x << ", Y: " << aimPoint.y;
          cv::putText(imgLowerHalf, aimText.str(), cv::Point(10, 90), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);
          
          if (leftWheel < 0.0f && rightWheel < 0.0f)
          {
            cv::putText(imgLowerHalf, "Reverse", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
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

          cv::arrowedLine(imgLowerHalf, arrowStart, arrowEnd, cv::Scalar(255, 0, 0), 3, cv::LINE_AA, 0, 0.2);
          cv::putText(imgLowerHalf, "Steering", arrowEnd + cv::Point2f(10, 0), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 2);
        }

        if (record)
          videoWriter2.write(imgLowerHalf);

        if (verbose && !nogui)
        {
          cv::namedWindow(sharedMemory->name().c_str(), cv::WINDOW_NORMAL);
          cv::resizeWindow(sharedMemory->name().c_str(), window_width, window_height);
          cv::imshow(sharedMemory->name().c_str(), imgLowerHalf);
          cv::waitKey(1);
        }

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
