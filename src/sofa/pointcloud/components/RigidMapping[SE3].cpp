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

#include <sofa/pointcloud/components/RigidMapping[SE3].h>
#include <sofa/core/ObjectFactory.h>
#include <sofa/helper/accessor/ReadAccessor.h>
#include <sofa/helper/accessor/WriteAccessor.h>

#include <liegroups/SE3.h>

namespace sofa::core
{

template<>
void registerToFactory<sofa::pointcloud::components::RigidMappingSE3>(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(sofa::core::ObjectRegistrationData("Map Rigid3d poses (e.g. gaussian splat position+orientation) by rigid frames, using Cosserat SE3: out[i] = frame[frameIndices[i]] o rest[i].")
                             .addCreator("RigidMappingSE3", "Rigid3d",
                                         std::make_shared<sofa::core::ObjectCreator<
                                             sofa::pointcloud::components::RigidMappingSE3>>()));
}

}

namespace sofa::pointcloud::components
{

using sofa::defaulttype::Rigid3Types;
using SE3d = sofa::component::cosserat::liegroups::SE3<double>;
using Vec3 = sofa::type::Vec<3, Rigid3Types::Real>;
using Quat = sofa::type::Quat<Rigid3Types::Real>;

namespace
{

// Rigid3 (translation + quaternion stored x,y,z,w) -> Cosserat SE3
SE3d toSE3(const Rigid3Types::Coord& r)
{
    const auto& q = r.getOrientation();
    const auto& c = r.getCenter();
    return SE3d(SE3d::Quaternion(q[3], q[0], q[1], q[2]),
                SE3d::Vector3(c[0], c[1], c[2]));
}

// Cosserat SE3 -> Rigid3
Rigid3Types::Coord toRigid3(const SE3d& T)
{
    const auto& q = T.rotation().quaternion();
    const auto& t = T.translation();
    return Rigid3Types::Coord(Vec3(t.x(), t.y(), t.z()), Quat(q.x(), q.y(), q.z(), q.w()));
}

Vec3 toVec3(const SE3d::Vector3& v)
{
    return Vec3(v.x(), v.y(), v.z());
}

} // namespace

RigidMappingSE3::RigidMappingSE3()
    : d_frameIndices(initData(&d_frameIndices, "frameIndices", "for each output DOF, the index of the frame in the input state"))
{
}

void RigidMappingSE3::init()
{
    // Default: every output DOF is mapped from frame 0.
    if (auto* to = getToModel())
    {
        auto wa = helper::getWriteAccessor(d_frameIndices);
        if (wa.size() != to->getSize())
            wa.resize(to->getSize(), 0);
    }

    Inherit::init();
}

/// Clamp the frame index of output DOF i to the valid range of the input state.
static size_t frameIndexOf(const helper::ReadAccessor<Data<type::vector<unsigned int>>>& idx,
                           size_t i, size_t nFrames)
{
    if (nFrames == 0)
        return 0;
    if (i < idx.size() && idx[i] < nFrames)
        return idx[i];
    return nFrames - 1;
}

void RigidMappingSE3::apply(const core::MechanicalParams*, Data<OutVecCoord>& out, const Data<InVecCoord>& in)
{
    const auto inA = helper::getReadAccessor(in);
    auto outA = helper::getWriteAccessor(out);
    const auto idx = helper::getReadAccessor(d_frameIndices);
    const auto rest = getToModel()->readRestPositions();
    const auto restA = getFromModel()->readRestPositions();

    if (inA.empty())
        return;

    // Frames as SE3
    std::vector<SE3d> frames(inA.size());
    for (size_t f = 0; f < inA.size(); ++f)
        frames[f] = toSE3(inA[f]).compose(toSE3(restA[f]).inverse());

    const size_t n = outA.size();
    for (size_t i = 0; i < n; ++i)
    {
        const size_t f = frameIndexOf(idx, i, frames.size());
        // out[i] = frame[f] o rest[i] : p' = R p + t, q' = q_R (x) q
        outA[i] = toRigid3(frames[f].compose(toSE3(rest[i])));
    }
}

void RigidMappingSE3::applyJ(const core::MechanicalParams*, Data<OutVecDeriv>& out, const Data<InVecDeriv>& in)
{
    const auto inA = helper::getReadAccessor(in);
    auto outA = helper::getWriteAccessor(out);
    const auto idx = helper::getReadAccessor(d_frameIndices);
    const auto rest = getToModel()->readRestPositions();
    const auto inPos = getFromModel()->readPositions();
    const auto inRestPos = getFromModel()->readRestPositions();

    if (inA.empty())
        return;

    std::vector<SE3d> frames(inPos.size());
    for (size_t f = 0; f < inPos.size(); ++f)
        frames[f] = toSE3(inPos[f]).compose(toSE3(inRestPos[f]).inverse());

    const size_t n = outA.size();
    for (size_t i = 0; i < n; ++i)
    {
        const size_t f = frameIndexOf(idx, i, frames.size());
        const InDeriv& v = inA[f]; // frame velocity (linear, angular)
        // r = R_frame * p_local, computed through the SE3 rotation action
        const Vec3 r = toVec3(frames[f].rotation().act(toSE3(rest[i]).translation()));
        // v_out = v_frame + w_frame x r,  w_out = w_frame
        outA[i].getVCenter() = v.getVCenter() + v.getVOrientation().cross(r);
        outA[i].getVOrientation() = v.getVOrientation();
    }
}

void RigidMappingSE3::applyJT(const core::MechanicalParams*, Data<InVecDeriv>& out, const Data<OutVecDeriv>& in)
{
    auto outA = helper::getWriteAccessor(out); // frame forces, accumulated
    const auto inA = helper::getReadAccessor(in);
    const auto idx = helper::getReadAccessor(d_frameIndices);
    const auto rest = getToModel()->readRestPositions();
    const auto inPos = getFromModel()->readPositions();
    const auto inRestPos = getFromModel()->readRestPositions();

    if (inPos.empty())
        return;

    std::vector<SE3d> frames(inPos.size());
    for (size_t f = 0; f < inPos.size(); ++f)
        frames[f] = toSE3(inPos[f]).compose(toSE3(inRestPos[f]).inverse());

    const size_t n = inA.size();
    for (size_t i = 0; i < n; ++i)
    {
        const size_t f = frameIndexOf(idx, i, frames.size());
        const Vec3 r = toVec3(frames[f].rotation().act(toSE3(rest[i]).translation()));
        outA[f].getVCenter() += inA[i].getVCenter();
        outA[f].getVOrientation() += r.cross(inA[i].getVCenter()) + inA[i].getVOrientation();
    }
}

}
