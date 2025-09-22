///////////////////////////////////////
// COMP/ELEC/MECH 450/550
// Project 2
// Authors: Quinn Ferguson,
// Date: 9/20/2025
//////////////////////////////////////

#include "CollisionChecking.h"
#include <Eigen/Dense>


bool isValidPoint(double x, double y, const std::vector<Rectangle>& obstacles)
{
    for (Rectangle rect : obstacles){
        if(x >= rect.x && x <= rect.x + rect.width && y >= rect.y && y <= rect.y+rect.height)
            return false;
    }
    return true;
}

bool isValidSquare(double x, double y, double theta, double sideLength, const std::vector<Rectangle>& obstacles,double hbound, double lbound)
{
    Eigen::Matrix3d square_hom;
    square_hom << cos(theta), -sin(theta), x,
                  sin(theta), cos(theta), y,
                  0, 0, 1;

    double l = sideLength/2;
    double square_vertices[4][2] = {{x-l,y-l},{x+l, y-l},{x-l,y+l},{x+l, y+l}};
    
    for(int i =0; i< 4; i++){
        Eigen::Vector3d p_hom = {square_vertices[i][0], square_vertices[i][1], 1};
        Eigen::Vector3d p_rotated = square_hom * p_hom;

        double x = p_rotated[0];
        double y = p_rotated[1];

        if(!isValidPoint(x, y, obstacles))
            return false;
        if(x >= hbound || x <= lbound || y >= hbound || y <= lbound)
            return false;
    }

    return true;

}



