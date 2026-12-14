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

#include <sofa/type/Vec.h>
using sofa::type::Vec3d ;

#include <sofa/helper/Utils.h>

#include <sofa/pointcloud/components/PointCloudContainer.h>
using sofa::pointcloud::components::PointCloudContainer;

namespace
{

class ContainerTest : public sofa::testing::BaseTest
{
public:
};

TEST_F(ContainerTest, checkInstanciation)
{
    PointCloudContainer container;
}

TEST_F(ContainerTest, checkLoadFromPlyFile)
{
    PointCloudContainer container;

    {
        EXPECT_MSG_EMIT(Error) ;
        ASSERT_FALSE(container.load("assets/non-existing"));
        ASSERT_FALSE(container.load("assets/non-existing.ply"));
    }

    {
        EXPECT_MSG_NOEMIT(Error) ;
        const std::string executable_directory = sofa::helper::Utils::getExecutableDirectory();
        auto fullpath = executable_directory+"/Sofa.PointCloud_test.d"+"/assets/splats/debug.ply";
        ASSERT_TRUE(container.load(fullpath));
        ASSERT_EQ(container.size(), 3);
    }
}

}
