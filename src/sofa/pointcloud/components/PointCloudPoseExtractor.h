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
#pragma once

#include <sofa/pointcloud/config.h>

#include <sofa/pointcloud/components/PointCloudContainer.h>
#include <sofa/core/objectmodel/BaseObject.h>
#include <sofa/defaulttype/RigidTypes.h>
#include <sofa/type/vector.h>

namespace sofa::pointcloud::components
{
using sofa::core::objectmodel::BaseObject;

/// Extract the poses (position + orientation) of every splat of a PointCloudContainer
/// and publish them in d_poses as a vector of Rigid3.
///
/// d_poses can be linked to the position of a MechanicalObject[Rigid3d] to initialize
/// a mechanical rigid cloud from a gaussian splat file:
///   node.addObject('PointCloudContainer', filename='cloud.ply', name='cloud')
///   node.addObject('PointCloudPoseExtractor', input='@./cloud', name='extractor')
///   node.addObject('MechanicalObject', template='Rigid3d', name='mechCloud', position='@./extractor.poses')
class PointCloudPoseExtractor : public BaseObject
{
public:
    SOFA_CLASS(PointCloudPoseExtractor, BaseObject);

    SingleLink<PointCloudPoseExtractor, PointCloudContainer, sofa::BaseLink::FLAG_STOREPATH | sofa::BaseLink::FLAG_STRONGLINK> l_input;

    /// One Rigid3 pose per splat: center = splat position, orientation = splat quaternion.
    Data<type::vector<sofa::defaulttype::Rigid3Types::Coord>> d_poses;

    PointCloudPoseExtractor();
    ~PointCloudPoseExtractor() override;

    void init() override;

    void update();
};

}
