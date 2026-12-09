/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU General Public License as published by the Free  *
* Software Foundation; either version 2 of the License, or (at your option)   *
* any later version.                                                          *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for    *
* more details.                                                               *
*                                                                             *
* You should have received a copy of the GNU General Public License along     *
* with this program. If not, see <http://www.gnuSceneCreator_test.org/licenses/>.              *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#include <sofa/testing/BaseTest.h>

#include <sofa/helper/Utils.h>

#include <sofa/pointcloud/components/PointCloudContainer.h>
using sofa::pointcloud::components::PointCloudContainer;

#include <sofa/pointcloud/components/PointCloudPoseExtractor.h>
using sofa::pointcloud::components::PointCloudPoseExtractor;

namespace
{

class PoseExtractorTest : public sofa::testing::BaseTest
{
public:
    bool checkInstanciation();
};

bool PoseExtractorTest::checkInstanciation()
{
    PointCloudPoseExtractor container;
    return true;
}

TEST_F(PoseExtractorTest, checkInstanciation)
{
    ASSERT_TRUE( checkInstanciation() );
}

TEST_F(PoseExtractorTest, checkExtraction)
{
    auto container = sofa::core::objectmodel::New<PointCloudContainer>();
    auto extractor = sofa::core::objectmodel::New<PointCloudPoseExtractor>();

    EXPECT_MSG_NOEMIT(Error) ;
    const std::string executable_directory = sofa::helper::Utils::getExecutableDirectory();
    auto fullpath = executable_directory+"/Sofa.PointCloud_test.d"+"/assets/splats/debug.ply";
    container->load(fullpath);
    extractor->l_input.set(container);
    ASSERT_EQ(extractor->d_poses.getValue().size(), 0);
    extractor->init();
    ASSERT_EQ(extractor->d_poses.getValue().size(), 3);
}

}
