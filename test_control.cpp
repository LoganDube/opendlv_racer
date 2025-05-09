#include <cluon-complete.hpp>
#include <opendlv/proxy/PedalPositionRequest.hpp>
#include <opendlv/proxy/GroundSteeringRequest.hpp>
#include <chrono>
#include <thread>
#include <iostream>

int32_t main(int32_t argc, char **argv)
{
    // Connect to the message bus
    cluon::OD4Session session{111, "239.255.76.56", 52056};

    std::cout << "DriveForward module running..." << std::endl;

    while (true)
    {
        // Send message to set forward pedal position (e.g., 0.2 means 20% throttle)
        opendlv::proxy::PedalPositionRequest pedalRequest;
        pedalRequest.position(0.2); // Adjust speed here
        cluon::data::TimeStamp now = cluon::time::now();
        session.send(pedalRequest, now);

        // Send message to keep steering straight (0.0 = straight)
        opendlv::proxy::GroundSteeringRequest steeringRequest;
        steeringRequest.groundSteering(0.0);
        session.send(steeringRequest, now);

        // Loop every 100 ms
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return 0;
}
