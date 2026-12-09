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

#include <sofa/defaulttype/RigidTypes.h>
using Rigid3Coord = sofa::defaulttype::RigidCoord<3, SReal>;
using sofa::type::Vec3;
using sofa::type::Quatd;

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

        const std::vector<Rigid3Coord> points = { {Vec3{0,0,0}, Quatd(0,0,0,1)} };
        for (const auto& p : points)
        {
            parentState.push_back(p);
            childState.push_back(p);
        }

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
