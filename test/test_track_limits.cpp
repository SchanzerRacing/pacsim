#include "competitionLogic.hpp"
#include "track/trackLoader.hpp"
#include <gtest/gtest.h>

TEST(TrackLimits, UnequalConeSpacingInConnectedHairpin)
{
    Eigen::Vector3d start, heading;
    Track track = loadMap("tracks/FSS22_V2.yaml", start, heading);
    ASSERT_TRUE(track.lanesFirstWithLastConnected);
    MainConfig config {};
    config.discipline = Discipline::AUTOCROSS;
    CompetitionLogic logic(std::make_shared<Logger>(), track, config);

    // Both lane boundaries are over 2 m away. All corners must fit at every yaw.
    Eigen::Vector3d position(-17.35, -6.73, 0.0);
    for (double yaw = 0.0; yaw < 6.28; yaw += 0.1)
    {
        Eigen::Vector3d orientation(0.0, 0.0, yaw);
        ASSERT_TRUE(logic.evaluateOffCourse(track, 1.0, position, orientation)) << yaw;
    }

    Eigen::Vector3d orientation = Eigen::Vector3d::Zero();
    position = Eigen::Vector3d(-23.0, -6.73, 0.0);
    EXPECT_FALSE(logic.evaluateOffCourse(track, 2.0, position, orientation));
}
