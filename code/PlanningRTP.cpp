#include "CollisionChecking.h"
#include "RTP.h"

#include <memory>
#include <ompl/base/spaces/DubinsStateSpace.h>
#include <ompl/base/spaces/ReedsSheppStateSpace.h>
#include <ompl/base/spaces/TrochoidStateSpace.h>
#include <ompl/base/ScopedState.h>
#include <ompl/geometric/SimpleSetup.h>
#include <boost/program_options.hpp>


namespace ob = ompl::base;
namespace namespace og = ompl::geometric;

void planPoint(const std::vector<Rectangle> & obstacles )
{
    // TODO: Plan for a point robot in the plane. 
}

void planBox(const std::vector<Rectangle> &  obstacles)
{
    // TODO: Plan for a square_box that rotates and translates in the plane.
    auto space(std::make_shared<ob::SE2StateSpace>());

    // Set bounds for the space
    ob::RealVectorBounds bounds(3);
    bounds.setLow(0);
    bounds.setHigh(5);
    space->setBounds(bounds);

    // Create state information variable
    auto si(std::make_shared<ob::SpaceInformation>(space));

    si->setStateValidityChecker([isValidSquare, obstacles, bounds](const ob::State *state){
        // Extract expected information from abstract state object
        const auto *se2state = state->as<ob::SE2StateSpace::StateType>();
        const auto *pos = se2state->as<ob::RealVectorStateSpace::StateType>(0);
        const auto *rot = se2state->as<ob::SO2StateSpace::StateType>(1);

        double x = *pos[0];
        double y = *pos[1];
        double theta = *rot;
        const double sideLen = 0.2;

        // Plug information into square validity checker
        return isValidSquare(x, y, theta, sideLen, obstacles, bounds.getHigh, bounds.getLow);

    });


}

void makeEnvironment1(std::vector<Rectangle> &  obstacles )
{

    // TODO: Fill in the vector of rectangles with your second environment.
}

void makeEnvironment2(std::vector<Rectangle> &  obstacles )
{
    // TODO: Fill in the vector of rectangles with your second environment.

}

int main(int /* argc */, char ** /* argv */)
{
    int robot, choice;
    std::vector<Rectangle> obstacles;

    do
    {
        std::cout << "Plan for: " << std::endl;
        std::cout << " (1) A point in 2D" << std::endl;
        std::cout << " (2) A rigid box in 2D" << std::endl;

        std::cin >> robot;
    } while (robot < 1 || robot > 2);

    do
    {
        std::cout << "In Environment: " << std::endl;
        std::cout << " (1) TODO" << std::endl;
        std::cout << " (2) TODO" << std::endl;

        std::cin >> choice;
    } while (choice < 1 || choice > 2);

    switch (choice)
    {
        case 1:
            makeEnvironment1(obstacles);
            break;
        case 2:
            makeEnvironment2(obstacles);
            break;
        default:
            std::cerr << "Invalid Environment Number!" << std::endl;
            break;
    }

    switch (robot)
    {
        case 1:
            planPoint(obstacles);
            break;
        case 2:
            planBox(obstacles);
            break;
        default:
            std::cerr << "Invalid Robot Type!" << std::endl;
            break;
    }

    return 0;
}