// [Unchanged headers and includes]
#include <cstdint>
#include <iostream>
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

void drawSteeringArrow(cv::Mat &img, float leftWheel, float rightWheel)
{
  cv::Point2f arrowStart(img.cols / 2.0f, img.rows); // bottom center
  cv::Point2f arrowEnd = arrowStart;
  const float epsilon = 1e-5f;
  if (leftWheel < 0.0f && rightWheel < 0.0f)
  {
    cv::putText(img, "Reverse", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
  }
  else if (std::abs(leftWheel + rightWheel) > epsilon)
  {
    arrowEnd = arrowStart + cv::Point2f((rightWheel - leftWheel) / (rightWheel + leftWheel) * 100, -100);
  }
  cv::arrowedLine(img, arrowStart, arrowEnd, cv::Scalar(255, 0, 0), 3, cv::LINE_AA, 0, 0.2);
  cv::putText(img, "Steering", arrowEnd + cv::Point2f(10, 0), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 0), 2);
}

void showMainWindow(const std::string &windowName, cv::Mat &img, int window_width, int window_height)
{
  cv::namedWindow(windowName.c_str(), cv::WINDOW_NORMAL);
  cv::resizeWindow(windowName.c_str(), window_width, window_height);
  cv::imshow(windowName.c_str(), img);
  cv::waitKey(1);
}

int32_t main(int32_t argc, char **argv)
{
  int32_t retCode{1};
  auto cmd = cluon::getCommandlineArguments(argc, argv);
  bool record{false};
  float speed = 0.0f;
  int min_gap_threshold = 50; // Minimum gap threshold for wall detection
  bool goalReached = false;
  float previousLeftWheel = 0.0f;
  float previousRightWheel = 0.0f;

  // Start time for the 3-second forward drive logic
  auto startTime = std::chrono::steady_clock::now();
  auto turnTime = std::chrono::steady_clock::now();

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
    if (cmd.count("speed"))
    {
      try
      {
        speed = std::stof(cmd["speed"]);
        printf("Speed set to: %f\n", speed);
      }
      catch (...)
      {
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
        videoWriter2.open(outputFilename2, codec, fps, cv::Size(width, height), true);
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
      float leftWheel = 0.0f;
      float rightWheel = 0.0f;

      while (od4.isRunning())
      {
        cv::Mat img;
        sharedMemory->wait();
        sharedMemory->lock();
        {
          cv::Mat wrapped(height, width, CV_8UC3, sharedMemory->data());
          img = wrapped.clone();
        }
        sharedMemory->unlock();

        if (record)
          videoWriter.write(img);

        // Convert to HSV
        cv::Mat hsv;
        cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);

        // Define two color ranges
        cv::Scalar lowerFloor(0, 0, 0), upperFloor(180, 79, 58); // e.g., blue
        cv::Scalar lowerWall(0, 0, 0), upperWall(180, 255, 29);  // e.g., yellow

        // Threshold to get binary masks
        cv::Mat maskFloor, maskWall;
        cv::inRange(hsv, lowerFloor, upperFloor, maskFloor);
        cv::inRange(hsv, lowerWall, upperWall, maskWall);

        // Detect transition region (edges between the two masks)
        cv::Mat transition;
        cv::bitwise_xor(maskFloor, maskWall, transition); // or use absdiff

        // Optional: dilate to emphasize contours
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::dilate(transition, transition, kernel);

        // Find contours
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(transition, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        // Show results

        cv::Mat edges;
        cv::Canny(transition, edges, 50, 150);

        std::vector<cv::Vec4i> lines;
        cv::HoughLinesP(edges, lines, 1, CV_PI / 180, 50, 50, 10);

        cv::Mat lineImg;
        cv::cvtColor(transition, lineImg, cv::COLOR_GRAY2BGR);

        float leftXStart = 0.0f, leftYStart = 0.0f;
        float leftXEnd = 0.0f, leftYEnd = 0.0f;
        float rightXStart = 0.0f, rightYStart = 0.0f;
        float rightXEnd = 0.0f, rightYEnd = 0.0f;

        for (auto line : lines)
        {
          // ignore all vertical lines
          if ((std::abs(line[0] - line[2]) < 10) || (line[1] < img.rows / 2) || (line[3] < img.rows / 2))
            continue;
          // orient lines such that the start point is always has the biggest y coordinate
          if (line[1] < line[3])
          {
            int tmpX = line[0];
            int tmpY = line[1];
            line[0] = line[2];
            line[1] = line[3];
            line[2] = tmpX;
            line[3] = tmpY;
          }
          if (line[0] < img.cols / 2)
          {
            // left line
            if (line[1] > leftYStart)
            {
              leftXStart = line[0];
              leftYStart = line[1];
              leftXEnd = line[2];
              leftYEnd = line[3];
            }
          }
          else
          {
            // right line
            if (line[1] > rightYStart)
            {
              rightXStart = line[0];
              rightYStart = line[1];
              rightXEnd = line[2];
              rightYEnd = line[3];
            }
          }
          // put the x and y coordinates of the line in the image as text
          cv::putText(lineImg, std::to_string(line[0]) + ", " + std::to_string(line[1]), cv::Point(line[0], line[1]), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
          cv::line(lineImg, cv::Point(line[0], line[1]), cv::Point(line[2], line[3]), cv::Scalar(0, 255, 0), 2);
        }

        // Calculate the angle for the left and right lines with angleRight = tan^-1((leftXEnd-leftXStart)/(leftYStart-leftYEnd))
        float angleLeft = 0.0f, angleRight = 0.0f;
        if (leftYStart > 0.0f && leftYEnd > 0.0f)
        {
          angleLeft = std::atan2(leftXEnd - leftXStart, leftYStart - leftYEnd);
        }
        if (rightYStart > 0.0f && rightYEnd > 0.0f)
        {
          angleRight = std::atan2(rightXStart - rightXEnd, rightYStart - rightYEnd);
        }

        // Calculate the definiton of the two lines y = m*x+b
        float mLeft = (leftYEnd - leftYStart) / (leftXEnd - leftXStart);
        float bLeft = leftYStart - mLeft * leftXStart;
        float mRight = (rightYEnd - rightYStart) / (rightXEnd - rightXStart);
        float bRight = rightYStart - mRight * rightXStart;
        // Draw the lines on the image
        cv::line(lineImg, cv::Point(static_cast<int>(leftXStart), static_cast<int>(leftYStart)), cv::Point(static_cast<int>(leftXEnd), static_cast<int>(leftYEnd)), cv::Scalar(255, 0, 0), 2);
        cv::line(lineImg, cv::Point(static_cast<int>(rightXStart), static_cast<int>(rightYStart)), cv::Point(static_cast<int>(rightXEnd), static_cast<int>(rightYEnd)), cv::Scalar(0, 0, 255), 2);

        // Calculate intersection point of the two lines
        float intersectionX = (bRight - bLeft) / (mLeft - mRight);
        float intersectionY = mLeft * intersectionX + bLeft;
        cv::Point2f intersectionPoint(intersectionX, intersectionY);
        cv::circle(lineImg, cv::Point(static_cast<int>(intersectionPoint.x), static_cast<int>(intersectionPoint.y)), 5, cv::Scalar(0, 255, 255), -1);

        cv::imshow("Detected Lines", lineImg);
        bool lineInBottomLeft = false;
        bool lineInBottomRight = false;
        bool horizontalLinePresent = false;

        // Variables to track closest points in bottom left and bottom right
        int closestLeftY = -1, closestLeftX = -1;
        int closestRightY = -1, closestRightX = -1;

        cv::Mat hsvBlue, blueGoal;
        cv::cvtColor(img, hsvBlue, cv::COLOR_BGR2HSV);
        cv::inRange(hsvBlue, cv::Scalar(95, 220, 189), cv::Scalar(108, 255, 247), blueGoal);

        std::vector<std::vector<cv::Point>> contours1;
        cv::findContours(blueGoal, contours1, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::Rect boundingBox;

        for (const auto &contour : contours1)
        {
          cv::drawContours(img, std::vector<std::vector<cv::Point>>{contour}, -1, cv::Scalar(0, 0, 255), 2);
          boundingBox = cv::boundingRect(contour);
          std::cout << "Width: " << boundingBox.width << std::endl;
          std::cout << "Height: " << boundingBox.height << std::endl;
          intersectionX = (boundingBox.x + boundingBox.width / 2.0f);
          std::cout << "Bounding Box Size: " << boundingBox.width * boundingBox.height << std::endl;

          if ((boundingBox.y > (img.rows * 5) / 6) && boundingBox.width * boundingBox.height > 5000 )
          {
            goalReached = true;
          }
        }

        for (const auto &line : lines)
        {
          // Check if start or end point is in bottom left corner
          bool startInBottomLeft = (line[0] < img.cols / 2) && (line[1] > 3 * img.rows / 4);
          if (startInBottomLeft)
          {
            lineInBottomLeft = true;
            // Track the closest (lowest y) point in bottom left
            if (startInBottomLeft && line[1] > closestLeftY)
            {
              closestLeftY = line[1];
              closestLeftX = line[0];
            }
          }

          // Check if start or end point is in bottom right corner
          bool startInBottomRight = (line[0] > img.cols / 2) && (line[1] > 3 * img.rows / 4);
          if (startInBottomRight)
          {
            lineInBottomRight = true;
            // Track the closest (lowest y) point in bottom right
            if (startInBottomRight && line[1] > closestRightY)
            {
              closestRightY = line[1];
              closestRightX = line[0];
            }
          }

          // Check if horizontal line is present
          if ((std::abs(line[1] - line[3]) < 10) && (line[1] > img.rows / 2))
          {
            horizontalLinePresent = true;
          }
        }

        // Optionally, draw the closest points for visualization
        if (closestLeftY != -1)
        {
          cv::circle(lineImg, cv::Point(closestLeftX, closestLeftY), 7, cv::Scalar(0, 255, 255), -1);
          cv::putText(lineImg, "Left", cv::Point(closestLeftX + 5, closestLeftY), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 255), 1);
        }
        if (closestRightY != -1)
        {
          cv::circle(lineImg, cv::Point(closestRightX, closestRightY), 7, cv::Scalar(255, 255, 0), -1);
          cv::putText(lineImg, "Right", cv::Point(closestRightX + 5, closestRightY), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 1);
        }
        // The coordinates (closestLeftX, closestLeftY) and (closestRightX, closestRightY) can be used to calculate an aim point later.

        // calculate the aim point as average x and y coordinates of the closest points
        cv::Point2f aimPoint;
        bool haveAimPoint = false;

        if (!lineInBottomLeft || !lineInBottomRight)
        {
          haveAimPoint = false;
        }
        else
        {
          // Calculate the average of the closest points
          haveAimPoint = true;
        }

        // put results of lineInBottomLeft etc in the image
        cv::putText(lineImg, "lineInBottomLeft: " + std::to_string(lineInBottomLeft), cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
        cv::putText(lineImg, "lineInBottomRight: " + std::to_string(lineInBottomRight), cv::Point(10, 55), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
        cv::putText(lineImg, "horizontalLine: " + std::to_string(horizontalLinePresent), cv::Point(10, 80), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
        cv::putText(lineImg, "angleLeft: " + std::to_string(angleLeft), cv::Point(10, 110), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
        cv::putText(lineImg, "angleRight: " + std::to_string(angleRight), cv::Point(10, 140), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
        cv::putText(lineImg, "We have Aimpoint: " + std::to_string(haveAimPoint), cv::Point(10, 170), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
        cv::putText(lineImg, "Aimpoint X:" + std::to_string(intersectionX), cv::Point(10, 200), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);
        cv::putText(lineImg, "AimPoint Y" + std::to_string(intersectionY), cv::Point(10, 230), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);

        // --- Improved centering logic ---
        auto currentTime = std::chrono::steady_clock::now();
        auto elapsedTime = std::chrono::duration_cast<std::chrono::seconds>(currentTime - startTime).count();
        if (goalReached)
        {
          std::cout << "Goal reached! Stopping the car." << std::endl;
          leftWheel = 0.5f;
          rightWheel = 0.5f;
          continue; // Skip the rest of the loop if goal is reached
        }

        else if (elapsedTime < 5)
        {
          leftWheel = speed * 0.5f;
          rightWheel = speed * 0.5f;
        }
        else if (!lineInBottomLeft)
        {
          turnTime = std::chrono::steady_clock::now();
          leftWheel = 0.3f * speed;
          rightWheel = 0.4f * speed;
        }
        else if ((contours1.size() > 0))
        {

          float centerX = img.cols / 2.0f;

          // Use center of first contour in contours1 instead of intersectionX
          cv::Rect firstBoundingBox = cv::boundingRect(contours1[0]);
          cv::drawContours(lineImg, contours1, 0, cv::Scalar(0, 0, 255), 2);
          if (firstBoundingBox.x < img.cols / 2)
          {
            float contourCenterX = firstBoundingBox.x + firstBoundingBox.width / 2.0f;
            // draw contourCenterX on the image
            cv::circle(lineImg, cv::Point(static_cast<int>(contourCenterX), static_cast<int>(img.rows / 2)), 5, cv::Scalar(10, 100, 20), -1);
            // print debug statement
            float error = (contourCenterX - centerX) / centerX; // -1 (far left) to +1 (far right)
            float kP = 0.4f;                                    // Proportional gain, tune as needed
            float correction = kP * error;
            leftWheel = speed * (0.5f + correction);
            rightWheel = speed * (0.5f - correction);
          }
          else
          {

            leftWheel = speed * 0.5f;
            rightWheel = speed * 0.35f;
          }
        }
        else if ((horizontalLinePresent && !lineInBottomRight) || (lineInBottomRight && fabs(angleRight) > 1.2) || (angleLeft > 1.2))
        {
          leftWheel = 0.4f * speed;
          rightWheel = 0.2f * speed;
        }

        else if (haveAimPoint)
        {
          // Calculate error: aimPoint.x - center of image
          float centerX = img.cols / 2.0f;
          std::cout << "Image Cols: " << img.cols << std::endl;

          float error = (intersectionX - centerX) / centerX; // -1 (far left) to +1 (far right)
          float kP = 0.4f;                                   // Proportional gain, tune as needed
          float correction = kP * error;
          leftWheel = speed * (0.5f + correction);
          rightWheel = speed * (0.5f - correction);
        }
        else
        {
          // If no lines detected, stop the car
          leftWheel = 0.5f;
          rightWheel = 0.5f;
        }
        cv::imshow("Detected Lines", lineImg);

        int scan_row = img.rows - 30; // Bottom scan line (adjust as needed)
        cv::Mat scan_line = maskWall.row(scan_row);

        // Count transitions (floor to wall and vice versa)
        std::vector<int> wall_edges;
        for (int i = 1; i < scan_line.cols; ++i)
        {
          if (scan_line.at<uchar>(0, i - 1) != scan_line.at<uchar>(0, i))
          {
            wall_edges.push_back(i);
          }
        }

        cv::line(img, cv::Point(0, scan_row), cv::Point(img.cols, scan_row), cv::Scalar(255, 0, 0), 2);
        for (int x : wall_edges)
        {
          cv::circle(img, cv::Point(x, scan_row), 5, cv::Scalar(0, 0, 255), -1);
        }

        if (wall_edges.size() == 0)
        {
        }

        else if (wall_edges.size() == 2)
        {
          int gap_width = wall_edges[1] - wall_edges[0];
          if (gap_width > min_gap_threshold)
          {
            // print out gap width
            std::cout << "Gap width: " << gap_width << std::endl;
          }
        }

        {
          std::lock_guard<std::mutex> lck(distancesMutex);
          std::cout << "front = " << front << ", rear = " << rear
                    << ", left = " << left << ", right = " << right << std::endl;
        }

        // Send the steering and acceleration/deceleration commands.
        opendlv::proxy::PedalPositionRequest leftPedal, rightPedal;
        if (!std::isfinite(leftWheel))
          leftWheel = 0.1f;
        if (!std::isfinite(rightWheel))
          rightWheel = 0.1f;

        // Apply stronger smoothing: 70% previous value, 30% new value
        leftWheel = 0.7f * previousLeftWheel + 0.3f * leftWheel;
        rightWheel = 0.7f * previousRightWheel + 0.3f * rightWheel;

        leftPedal.position(leftWheel);
        rightPedal.position(rightWheel);
        previousLeftWheel = leftWheel;
        previousRightWheel = rightWheel;
        od4.send(leftPedal, cluon::time::now(), 0);
        od4.send(rightPedal, cluon::time::now(), 1);

        // print left and right wheel values
        std::cout << "Left Wheel: " << leftWheel << ", Right Wheel: " << rightWheel << std::endl;

        if (!nogui)
        {
          drawSteeringArrow(img, leftWheel, rightWheel);
        }

        if (record)
        {
          videoWriter2.write(lineImg);
        }

        if (verbose && !nogui)
        {
          showMainWindow(sharedMemory->name(), img, window_width, window_height);
        }
      }
    }
    retCode = 0;
  }
  return retCode;
}
