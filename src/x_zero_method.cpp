#include "urban_road_filter/data_structures.hpp"


float params::angleFilter1;     // angle given by three points, while keeping X = 0
float params::curbHeight;       // estimated minimal height of the curb
int params::curbPoints;         // estimated number of points on the curb

void Detector::xZeroMethod(std::vector<std::vector<Point3D>>& array3D, int index, int* indexArray)
{
    // Step 1: Filtering the non-road points
    int p2, p3; // 2nd and 3rd points being examined

    // Declare variables used in the calculations
    float alpha, x1, x2, x3, d, bracket;
     /*
    --> alpha - angle between the three points and the two vectors
    --> x1, x2, x3 - length of the sides of the triangle given by the three points
    --> curbPoints - estimated number of points on the roadside
    --> va1, va2, vb1, vb2 - the two vectors
    --> max1, max2 - not only angle, but height needs to be checked as well
    --> d - distance between the two outermost points - the rotation of the LiDAR and arc gaps make it necessary
        d - this variable also gets used later on in the code
    */
    for (int i = 0; i < index; i++)
    {
        // Assign new Y values while keeping X = 0
        for (int j = 1; j < indexArray[i]; j++)
        {
            array3D[i][j].newY = array3D[i][j - 1].newY + 0.0100;
        }

        // Evaluate the points in an arc using the x-zero method
        for (int j = params::curbPoints; j <= (indexArray[i] - 1) - params::curbPoints; j++)
        {
            p2 = j + params::curbPoints / 2;
            p3 = j + params::curbPoints;

            // Compute distance d between the outermost points
            d = std::sqrt(
                  std::pow(array3D[i][p3].p.x - array3D[i][j].p.x, 2) +
                  std::pow(array3D[i][p3].p.y - array3D[i][j].p.y, 2)
                );

            // Process only if the distance is less than 5 meters
            if (d < 5.0000)
            {
                x1 = std::sqrt(
                        std::pow(array3D[i][p2].newY - array3D[i][j].newY, 2) +
                        std::pow(array3D[i][p2].p.z - array3D[i][j].p.z, 2)
                     );
                x2 = std::sqrt(
                        std::pow(array3D[i][p3].newY - array3D[i][p2].newY, 2) +
                        std::pow(array3D[i][p3].p.z - array3D[i][p2].p.z, 2)
                     );
                x3 = std::sqrt(
                        std::pow(array3D[i][p3].newY - array3D[i][j].newY, 2) +
                        std::pow(array3D[i][p3].p.z - array3D[i][j].p.z, 2)
                     );

                // Calculate the cosine of the angle using the cosine law
                bracket = (std::pow(x3, 2) - std::pow(x1, 2) - std::pow(x2, 2)) / (-2 * x1 * x2);

                // Clamp the value within -1 to 1 to avoid domain errors for acos
                if (bracket < -1)
                    bracket = -1;
                else if (bracket > 1)
                    bracket = 1;

                // Compute the angle in degrees
                alpha = std::acos(bracket) * 180 / M_PI;

                // Check conditions and mark the curb point accordingly
                if (alpha <= params::angleFilter1 &&
                    (std::abs(array3D[i][j].p.z - array3D[i][p2].p.z) >= params::curbHeight ||
                     std::abs(array3D[i][p3].p.z - array3D[i][p2].p.z) >= params::curbHeight) &&
                    std::abs(array3D[i][j].p.z - array3D[i][p3].p.z) >= 0.05)
                {
                    array3D[i][p2].isCurbPoint = 2;
                }
            }
        }
    }
}