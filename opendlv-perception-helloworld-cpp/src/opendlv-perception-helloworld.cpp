/*
 * Copyright (C) 2024 OpenDLV
 */

#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>

#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <opencv2/videoio.hpp> // for VideoWriter

#include "cluon-complete.hpp"
#include "opendlv-message-standard.hpp"

int32_t main(int32_t argc, char **argv)
{
  int32_t retCode{1};
  auto cmd = cluon::getCommandlineArguments(argc, argv);
  bool record{false};
  if ((0 == cmd.count("cid")) || (0 == cmd.count("name")) ||
      (0 == cmd.count("width")) || (0 == cmd.count("height")))
  {
    std::cout << argv[0]
              << " attaches to a shared memory area containing an ARGB image."
              << std::endl;
    std::cout << "Usage:   " << argv[0] << " "
              << "--cid=<OD4 session> --name=<name of shared memory area> "
                 "--width=<width of the video> --height=<height of the video> "
                 "[--verbose] [--record]"
              << std::endl;
    std::cout << "Example: " << argv[0] << " "
              << "--cid=112 --name=img.argb --width=640 --height=480 --verbose --record"
              << std::endl;
  }
  else
  {
    record = (cmd.count("record") != 0);
    std::string const name{cmd["name"]};
    uint32_t const width{static_cast<uint32_t>(std::stoi(cmd["width"]))};
    uint32_t const height{static_cast<uint32_t>(std::stoi(cmd["height"]))};
    bool const verbose{cmd.count("verbose") != 0};

    // Attach to the shared memory.
    std::unique_ptr<cluon::SharedMemory> sharedMemory{
        new cluon::SharedMemory{name}};
    if (sharedMemory && sharedMemory->valid())
    {
      std::clog << argv[0] << ": Attached to shared memory '"
                << sharedMemory->name() << " (" << sharedMemory->size()
                << " bytes)." << std::endl;

      // Interface to a running OD4 session; here, you can send and
      // receive messages.
      cluon::OD4Session od4{static_cast<uint16_t>(std::stoi(cmd["cid"]))};

      // Handler to receive distance readings (realized as C++ lambda).
      std::mutex distancesMutex;
      float front{0};
      float rear{0};
      float left{0};
      float right{0};
      auto onDistance = [&distancesMutex, &front, &rear, &left, &right](
                            cluon::data::Envelope &&env)
      {
        auto senderStamp = env.senderStamp();
        // Now, we unpack the cluon::data::Envelope to get the desired
        // DistanceReading.
        opendlv::proxy::DistanceReading dr =
            cluon::extractMessage<opendlv::proxy::DistanceReading>(
                std::move(env));

        // Store distance readings.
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
      // Finally, we register our lambda for the message identifier for
      // opendlv::proxy::DistanceReading.
      od4.dataTrigger(opendlv::proxy::DistanceReading::ID(), onDistance);

      cv::VideoWriter videoWriter;
      std::string outputFilename = "recording.avi";
      int codec = cv::VideoWriter::fourcc('M', 'J', 'P', 'G'); // or 'X', 'V', 'I', 'D'
      double fps = 30.0;

      videoWriter.open(outputFilename, codec, fps, cv::Size(width, height), true);
      if (!videoWriter.isOpened())
      {
        std::cerr << "Could not open the output video file for write." << std::endl;
        return 1;
      }

      cv::VideoWriter videoWriter2;
      std::string outputFilename2 = "recording2.avi";

      videoWriter2.open(outputFilename2, codec, fps, cv::Size(width, height), true);
      if (!videoWriter2.isOpened())
      {
        std::cerr << "Could not open the output video file for write." << std::endl;
        return 1;
      }

      int window_width = 480;
      int window_height = 360;

      


      bool isTriangle = false;
      bool correctArea = false;
      bool correctAspectRatio = false;
      // print window height
      // Endless loop; end the program by pressing Ctrl-C.
      while (od4.isRunning())
      {
        cv::Mat img;

        // Wait for a notification of a new frame.
        sharedMemory->wait();

        // Lock the shared memory.
        sharedMemory->lock();
        {
          // Copy image into cvMat structure.
          // Be aware of that any code between lock/unlock is blocking
          // the camera to provide the next frame. Thus, any
          // computationally heavy algorithms should be placed outside
          // lock/unlock
          cv::Mat wrapped(height, width, CV_8UC3, sharedMemory->data());
          img = wrapped.clone();
        }

        sharedMemory->unlock();
        if (record)
        {
          videoWriter.write(img);
        }

        cv::Mat hsvBlue;
        cv::cvtColor(img, hsvBlue, cv::COLOR_BGR2HSV);
        cv::Scalar hsvBlueLow(0, 0, 0);
        cv::Scalar hsvBlueHigh(180, 232, 100); // adjusted range
        cv::Mat blueCones;
        cv::inRange(hsvBlue, hsvBlueLow, hsvBlueHigh, blueCones);

        cv::namedWindow("Blue Cones", cv::WINDOW_NORMAL);
        cv::resizeWindow("Blue Cones", window_width, window_height);
        cv::imshow("Blue Cones", blueCones);

        cv::Mat hsvYellow;
        cv::cvtColor(img, hsvYellow, cv::COLOR_BGR2HSV);
        cv::Scalar hsvYellowLow(13, 150, 62); // adjusted range
        cv::Scalar hsvYellowHigh(40, 218, 191);
        cv::Mat yellowCones;
        cv::inRange(hsvYellow, hsvYellowLow, hsvYellowHigh, yellowCones);

        // Combine both
        cv::Mat combinedCones;
        cv::bitwise_or(yellowCones, blueCones, combinedCones);

        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(combinedCones, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        std::vector<cv::Point> approx;
        double area;
        float aspectRatio;
        cv::Rect boundingBox;

        cv::Point2f aimPoint(0, 0); // Center of the image
        int validContours = 0;

        for (const auto &contour : contours)
        {
          // Check if shape is a triangle
          double epsilon = 0.04 * cv::arcLength(contour, true); // Adjust epsilon if needed
          cv::approxPolyDP(contour, approx, epsilon, true);

          // Check if it's a triangle
          if (approx.size() == 3)
          {
            isTriangle = true;
          }
          else
          {
            isTriangle = false;
          }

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
          if (static_cast<unsigned int>(boundingBox.y) < height / 2)
          {
            continue;
          }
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
          else if (!isTriangle)
          {
            color = cv::Scalar(255, 0, 0); // Blue: not a triangle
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
            cv::drawContours(img, std::vector<std::vector<cv::Point>>{contour}, -1, cv::Scalar(0, 255, 0), 2);

            // Prepare the text to display
            std::ostringstream text;
            text << "x: " << boundingBox.x << ", ";
            text << "y: " << boundingBox.y << ", ";
            text << "sites: " << approx.size() << ", ";
            text << "isTriangle: " << (isTriangle ? "Yes" : "No") << ", ";
            text << "Area: " << area << ", ";
            text << "Aspect Ratio: " << aspectRatio << ", ";

            // Calculate the position for the text (top-left corner of the bounding box)
            cv::Point textPosition(boundingBox.x, boundingBox.y - 10);

            // Put the text on the image
            cv::putText(img, text.str(), textPosition, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);

            // Aim point model

            aimPoint.x += boundingBox.x;
            aimPoint.y += boundingBox.y;
            validContours++;
          }
        }
        // Calculate the average aim point
        if (validContours > 0)
        {
          aimPoint.x /= validContours;
          aimPoint.y /= validContours;

          // Draw the aim point on the image
          cv::circle(img, aimPoint, 5, cv::Scalar(0, 0, 255), -1); // Red circle for aim point
          cv::putText(img, "Aim Point", aimPoint + cv::Point2f(10, -10), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1);
        }

        if (record)
        {
          videoWriter2.write(img);
        }

        cv::namedWindow("Combined Cones", cv::WINDOW_NORMAL);
        cv::resizeWindow("Combined Cones", window_width, window_height);
        cv::imshow("Combined Cones", combinedCones);

        // Display image.

        if (verbose)
        {
          cv::namedWindow(sharedMemory->name().c_str(), cv::WINDOW_NORMAL);
          cv::resizeWindow(sharedMemory->name().c_str(), window_width, window_height);
          cv::imshow(sharedMemory->name().c_str(), img);
          cv::waitKey(1);
        }

        ////////////////////////////////////////////////////////////////
        // Do something with the distance readings if wanted.
        {
          std::lock_guard<std::mutex> lck(distancesMutex);
          std::cout << "front = " << front << ", "
                    << "rear = " << rear << ", "
                    << "left = " << left << ", "
                    << "right = " << right << "." << std::endl;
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
