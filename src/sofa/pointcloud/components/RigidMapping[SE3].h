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

#include <sofa/core/Mapping.h>
#include <sofa/defaulttype/RigidTypes.h>
#include <sofa/type/vector.h>

namespace sofa::pointcloud::components
{

/// Map Rigid3d poses (e.g. the position+orientation of gaussian splats) by rigid frames.
///
/// In = Out = Rigid3d. The input state (link "input") holds the frames, the output
/// state (link "output") holds the mapped poses. For each output DOF i,
/// d_frameIndices[i] gives the index of the frame in the input state, and
///   out[i] = frame[frameIndices[i]] ∘ rest[i]
/// where rest[i] is the output rest position (the local pose):
///   p' = R p + t,  q' = q_R ⊗ q.
///
/// The rigid-transform math is implemented with Cosserat liegroups::SE3
/// (hence the file name): Rigid3 poses are converted to SE3, composed with
/// SE3::compose, and converted back.
///
/// Registered in the ObjectFactory as "RigidMapping[Rigid3d]".
class RigidMappingSE3 : public sofa::core::Mapping<sofa::defaulttype::Rigid3Types, sofa::defaulttype::Rigid3Types>
{
public:
    using In = sofa::defaulttype::Rigid3Types;
    using Out = sofa::defaulttype::Rigid3Types;
    using Inherit = sofa::core::Mapping<In, Out>;

    SOFA_CLASS(RigidMappingSE3, Inherit);

    using InCoord = typename In::Coord;
    using InDeriv = typename In::Deriv;
    using InVecCoord = typename In::VecCoord;
    using InVecDeriv = typename In::VecDeriv;
    using OutCoord = typename Out::Coord;
    using OutDeriv = typename Out::Deriv;
    using OutVecCoord = typename Out::VecCoord;
    using OutVecDeriv = typename Out::VecDeriv;

    /// For each output DOF, the index of the frame in the input state.
    Data<type::vector<unsigned int>> d_frameIndices;

    RigidMappingSE3();

    void init() override;

    void apply(const core::MechanicalParams* mparams, Data<OutVecCoord>& out, const Data<InVecCoord>& in) override;
    void applyJ(const core::MechanicalParams* mparams, Data<OutVecDeriv>& out, const Data<InVecDeriv>& in) override;
    void applyJT(const core::MechanicalParams* mparams, Data<InVecDeriv>& out, const Data<OutVecDeriv>& in) override;
};

}
