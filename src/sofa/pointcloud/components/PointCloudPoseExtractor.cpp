/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2025 CNRS, INRIA, USTL, UJF, CNRS, MGH               *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                              *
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
#include <sofa/pointcloud/fwd.h>

#include <sofa/pointcloud/components/PointCloudPoseExtractor.h>
#include <sofa/core/ObjectFactory.h>
#include <sofa/helper/accessor/ReadAccessor.h>
#include <sofa/helper/accessor/WriteAccessor.h>

namespace sofa::core
{

template<>
void registerToFactory<sofa::pointcloud::components::PointCloudPoseExtractor>(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(sofa::core::ObjectRegistrationData("Extract the Rigid3 poses (position + orientation) of every splat of a PointCloudContainer into a linkable Data, e.g. to initialize a MechanicalObject[Rigid3d].")
                             .add<sofa::pointcloud::components::PointCloudPoseExtractor>());
}

}

namespace sofa::pointcloud::components
{

using sofa::defaulttype::Rigid3Types;
using Vec3 = sofa::type::Vec<3, Rigid3Types::Real>;
using Quat = sofa::type::Quat<Rigid3Types::Real>;

PointCloudPoseExtractor::PointCloudPoseExtractor()
    : l_input(initLink("input", "the source PointCloudContainer"))
    , d_poses(initData(&d_poses, "poses", "one Rigid3 pose per splat: center = position, orientation = quaternion"))
{
}

PointCloudPoseExtractor::~PointCloudPoseExtractor()
{
}

void PointCloudPoseExtractor::init()
{
    if(isComponentStateValid())
        return;

    Inherit1::init();

    if(!l_input)
    {
        msg_error() << "Missing link 'input' to a valid PointCloudContainer.";
        d_componentState = core::objectmodel::ComponentState::Invalid;
        return;
    }

    update();

    // Re-extract whenever the input container (re)loads or changes state
    addUpdateCallback("updatePoses", {&l_input->d_componentState}, [this](const sofa::core::DataTracker&){
        if(!l_input->isComponentStateValid())
        {
            msg_warning() << "The input PointCloudContainer is in an invalid state";
            return sofa::core::objectmodel::ComponentState::Invalid;
        }
        update();
        return sofa::core::objectmodel::ComponentState::Valid;
    }, {&d_poses});

    d_componentState = core::objectmodel::ComponentState::Valid;
}

void PointCloudPoseExtractor::update()
{
    if(!l_input || !l_input->data)
        return;

    const GaussianData& g = *(l_input->data);
    auto poses = helper::getWriteAccessor(d_poses);
    poses.resize(g.size());

    for(size_t i=0; i<g.size(); ++i)
    {
        const auto& p = g.xyz.row(i);
        const auto& q = g.rot.row(i); // quaternion stored as w,x,y,z
        Quat orient(static_cast<Rigid3Types::Real>(q(1)), static_cast<Rigid3Types::Real>(q(2)),
                    static_cast<Rigid3Types::Real>(q(3)), static_cast<Rigid3Types::Real>(q(0)));
        orient.normalize();
        poses[i] = Rigid3Types::Coord(Vec3(static_cast<Rigid3Types::Real>(p(0)),
                                           static_cast<Rigid3Types::Real>(p(1)),
                                           static_cast<Rigid3Types::Real>(p(2))),
                                      orient);
    }
}

}
