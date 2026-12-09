/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/

#include <sofa/component/mapping/testing/MappingTestCreation.h>

#include <sofa/type/Vec.h>
#include <sofa/type/Mat.h>
using sofa::type::Vec3d ;
using sofa::type::Mat3x3 ;

#include <sofa/pointcloud/components/RigidMapping[SE3].h>
using sofa::pointcloud::components::RigidMappingSE3;

namespace
{

class RigidMappingSE3Test : public sofa::mapping_test::Mapping_test<RigidMappingSE3>
{
public:
    bool test()
    {
        auto mapping = dynamic_cast<RigidMappingSE3*>(this->mapping);

        Mapping::InVecCoord parentState;
        Mapping::OutVecCoord childState;

        const std::vector<Vec3d> points = { Vec3d(0,0,0), Vec3d(1,0,0), Vec3d(0,1,0),
                                             Vec3d(0,0,1), Vec3d(1,2,3), Vec3d(-1,0.5,2) };
        // for (const auto& p : points)
        // {
        //     parentState.push_back(p);
        //     // y = x + F(x) = (I+A) x + b
        //     childState.push_back(Vec3d(p[0] + field->getValue(p)[0],
        //                                p[1] + field->getValue(p)[1],
        //                                p[2] + field->getValue(p)[2]));
        // }

        assert(parentState.size() == childState.size() && "If size mismatch tests are broken");

        return runTest(parentState, childState);
    }
};

TEST_F( RigidMappingSE3Test , test )
{
    setTestExecution(RigidMappingSE3Test::TEST_ASSEMBLY_API, false);
    setTestExecution(RigidMappingSE3Test::TEST_GEOMETRIC_STIFFNESS, false);
    errorMax = 1e-6;
    ASSERT_TRUE(test());
}

}
