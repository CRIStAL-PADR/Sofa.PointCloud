/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2025 CNRS, INRIA, USTL, UJF, CNRS, MGH               *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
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
#include <sofa/pointcloud/fwd.h>
#include <sofa/pointcloud/components/PointCloudRenderer.h>
#include <sofa/pointcloud/components/PointCloudVisualModel.h>
#include <sofa/core/visual/VisualParams.h>
#include <sofa/core/ObjectFactory.h>
#include <fstream>
#include <filesystem>
#include <Eigen/Dense>
#include <sofa/helper/system/FileRepository.h>
#include <sofa/pointcloud/components/PointCloudRendererBackend.h>
#include <sofa/helper/ScopedAdvancedTimer.h>

namespace sofa::core
{

template<>
void registerToFactory<sofa::pointcloud::components::PointCloudRenderer>(sofa::core::ObjectFactory* factory)
{
    factory->registerObjects(core::ObjectRegistrationData("A point cloud renderer.")
                                 .add< sofa::pointcloud::components::PointCloudRenderer >());
}

}

namespace sofa::pointcloud::components
{

PointCloudRenderer::PointCloudRenderer() :
    l_targetNode(initLink("targetNode", "Link to the node to start rendering from"))
    , l_camera(initLink("camera", "link to the camera used to render"))
    , d_renderMode(initData(&d_renderMode, "color_sh_0", "renderMode", "Visualization method, select the spherical harmonics, gaussian or depth values"))
    , d_withCuda(initData(&d_withCuda, true, "withCuda", "Use the CUDA based rendering of point cloud for high performance, default=true"))
{
    helper::OptionsGroup methodOptions{"COLOR_SH_0",
                                       "COLOR_SH_1",
                                       "COLOR_SH_2",
                                       "COLOR_SH_3",
                                       "DEPTH",
                                       "GAUSS_BALL",
                                       "SURFEL"};
    methodOptions.setSelectedItem(0);
    d_renderMode.setValue(methodOptions);
}

namespace fs = std::filesystem;
std::string readFile(fs::path path)
{
    // Open the stream to 'lock' the file.
    std::ifstream f(path, std::ios::in | std::ios::binary);

    // Obtain the size of the file.
    const auto sz = fs::file_size(path);

    // Create a buffer.
    std::string result(sz, '\0');

    // Read the whole file into the buffer.
    f.read(result.data(), sz);

    return result;
}

PointCloudRenderer::~PointCloudRenderer() {}

void PointCloudRenderer::init()
{
    Inherit1::init();
    if(!l_targetNode)
    {
        l_targetNode.set(dynamic_cast<sofa::simulation::Node*>(getContext()));
    }
}

void PointCloudRenderer::doInitVisual(const sofa::core::visual::VisualParams* vparams)
{
    if (!sofa::gl::GLSLShader::InitGLSL())
    {
        msg_info() << "InitGLSL failed" ;
        return;
    }

    auto vtx = helper::system::DataRepository.getFile("shaders/gaussian_splatting.vert");
    auto fg = helper::system::DataRepository.getFile("shaders/gaussian_splatting.frag");
    auto geom = helper::system::DataRepository.getFile("shaders/gaussian_splatting.geom");

    shader.SetVertexShaderFileName(vtx);
    shader.SetFragmentShaderFileName(fg);
    shader.SetGeometryShaderFileName(geom);
    shader.InitShaders();

    glGenVertexArrays(1, &_vao);
    glGenBuffers(1, &_vbo);
    glBindVertexArray(_vao);
    glBindBuffer(GL_ARRAY_BUFFER, _vbo);

    glGenBuffers(7, _ssbo_splat);
    for(auto i = 0;i<6;i++)
    {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[i]);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, i, _ssbo_splat[i]);
    }
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

    // Initialize the interop-buffer
    interop_positions = PointCloudRendererBackend::createBuffer<float>(_ssbo_splat[SplatProperty::POSITION]);
    interop_depths = PointCloudRendererBackend::createBuffer<float>(_ssbo_splat[SplatProperty::DEPTHS]);
    interop_indices = PointCloudRendererBackend::createBuffer<int>(_ssbo_splat[SplatProperty::INDEX]);

    if(!PointCloudRendererBackend::hasCuda()){
        d_withCuda.setValue(false);
        msg_warning() << "CUDA is not detected, falling back to pure (low performance) opengl renderer.";
    }else{
        msg_info() << "CUDA detected.";
    }
}

void PointCloudRenderer::doUpdateVisual(const sofa::core::visual::VisualParams* vparams)
{
    SOFA_UNUSED(vparams);
}

void clear(GaussianData& data)
{
    data.xyz.resize(0, data.xyz.cols());
    data.sh.resize(0, data.sh.cols());
    data.opacity.resize(0, data.opacity.cols());
    data.rot.resize(0, data.rot.cols());
    data.scale.resize(0, data.scale.cols());
}

void append(Eigen::MatrixXf& dest, const Eigen::MatrixXf& src)
{
    assert(dest.cols() == src.cols());

    int oldRows = dest.rows();
    dest.conservativeResize(dest.rows() + src.rows(), src.cols());
    dest.block(oldRows, 0, src.rows(), src.cols()) = src;
}

template<int Size>
void append(Eigen::Matrix<float, Eigen::Dynamic, Size, Eigen::RowMajor>& dest,
            const Eigen::Matrix<float, Eigen::Dynamic, Size, Eigen::RowMajor>& src)
{
    assert(dest.cols() == src.cols());

    int oldRows = dest.rows();
    dest.conservativeResize(dest.rows() + src.rows(), src.cols());
    dest.block(oldRows, 0, src.rows(), src.cols()) = src;
}

void append(Eigen::Matrix<float, Eigen::Dynamic, 1>& dest,
            const Eigen::Matrix<float, Eigen::Dynamic, 1>& src)
{
    assert(dest.cols() == src.cols());

    int oldRows = dest.rows();
    dest.conservativeResize(dest.rows() + src.rows(), src.cols());
    dest.block(oldRows, 0, src.rows(), src.cols()) = src;
}

// Append rigid poses (position + orientation) to the xyz/rot tables.
// rot stores quaternions as (w, x, y, z), while Rigid3Types::Coord stores them as (x, y, z, w).
void append(Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xyz,
            Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor>& rot,
            const type::vector<defaulttype::Rigid3Types::Coord>& poses)
{
    assert(xyz.cols() == 3);
    assert(rot.cols() == 4);
    assert(xyz.rows() == rot.rows());

    const Eigen::Index oldRows = xyz.rows();
    const Eigen::Index count = static_cast<Eigen::Index>(poses.size());
    xyz.conservativeResize(oldRows + count, 3);
    rot.conservativeResize(oldRows + count, 4);

    for (Eigen::Index i = 0; i < count; ++i)
    {
        const auto& pose = poses[static_cast<size_t>(i)];
        const auto& center = pose.getCenter();
        const auto& q = pose.getOrientation();
        xyz.row(oldRows + i) << static_cast<float>(center[0]), static_cast<float>(center[1]), static_cast<float>(center[2]);
        rot.row(oldRows + i) << static_cast<float>(q[3]), static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2]);
    }
}

// Update existing rows of the xyz/rot tables from rigid poses, starting at row 'offset'.
// Same layout as append: rot stores quaternions as (w, x, y, z), while Rigid3Types::Coord stores them as (x, y, z, w).
void update(Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xyz,
            Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor>& rot,
            const type::vector<defaulttype::Rigid3Types::Coord>& poses,
            Eigen::Index offset = 0)
{
    assert(xyz.cols() == 3);
    assert(rot.cols() == 4);
    assert(xyz.rows() == rot.rows());
    assert(offset >= 0);
    assert(offset + static_cast<Eigen::Index>(poses.size()) <= xyz.rows());

    const Eigen::Index count = static_cast<Eigen::Index>(poses.size());
    for (Eigen::Index i = 0; i < count; ++i)
    {
        const auto& pose = poses[static_cast<size_t>(i)];
        const auto& center = pose.getCenter();
        const auto& q = pose.getOrientation();
        xyz.row(offset + i) << static_cast<float>(center[0]), static_cast<float>(center[1]), static_cast<float>(center[2]);
        rot.row(offset + i) << static_cast<float>(q[3]), static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2]);
    }
}


void append(GaussianData& dest, const GaussianData& src)
{
    append(dest.xyz, src.xyz);
    append(dest.sh, src.sh);
    append(dest.opacity, src.opacity);
    append(dest.scale, src.scale);
    append(dest.rot, src.rot);
}

std::vector<int> range(int maxSize)
{
    std::vector<int> tmp {maxSize};
    for(auto i=0;i<maxSize;++i) tmp.emplace_back(i);
    return tmp;
}


void PointCloudRenderer::transform(float scale,
                                   const std::vector<defaulttype::Rigid3Types::Coord>& globalToLocalFrames,
                                   const std::vector<defaulttype::Rigid3Types::Coord>& initFrames,
                                   const std::vector<defaulttype::Rigid3Types::Coord>& currentFrames,
                                   const std::vector<std::vector<int>>& frameIndices,
                                   const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& srcPositions,
                                   Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& dstPositions,
                                   const Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor>& srcOrientations,
                                   Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor>& dstOrientations,
                                   Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& scales, int offset)
{
    for(size_t frameIndex=0;frameIndex<frameIndices.size();++frameIndex)
    {
        auto frameCenter = currentFrames[frameIndex].getCenter(); // + globalToLocalFrames[frameIndex].getCenter();
        auto frameInitCenter = initFrames[frameIndex].getCenter(); // + globalToLocalFrames[frameIndex].getCenter();
        auto frameOrientation = currentFrames[frameIndex].getOrientation(); // + globalToLocalFrames[frameIndex].getOrientation();
        auto frameInitOrientation = initFrames[frameIndex].getOrientation();

        auto T = Eigen::Translation<float,3>(frameCenter.x(), frameCenter.y(), frameCenter.z());
        auto Tinv = Eigen::Translation<float,3>(frameInitCenter.x(), frameInitCenter.y(), frameInitCenter.z());
        auto R = Eigen::Quaternion<float>(frameOrientation[3], frameOrientation[0], frameOrientation[1], frameOrientation[2]);
        auto Rinv = Eigen::Quaternion<float>(frameInitOrientation[3], frameInitOrientation[0], frameInitOrientation[1], frameInitOrientation[2]);
        auto S = Eigen::UniformScaling<float>(scale);

        auto neutralTR = T * R * (Rinv * Tinv).inverse();
        auto neutralR = R * Rinv.inverse();
        for(size_t i=0;i<frameIndices[frameIndex].size(); ++i)
        {
            auto vtxIndex = frameIndices[frameIndex][i];

            Eigen::Vector3f worldPosition = srcPositions.row(vtxIndex).transpose();
            dstPositions.row(vtxIndex+offset) = neutralTR * worldPosition;

            auto tmp = srcOrientations.row(vtxIndex);
            Eigen::Quaternionf worldOrientation = neutralR * Eigen::Quaternionf{tmp(0), tmp(1), tmp(2), tmp(3)};

            dstOrientations.row(vtxIndex+offset)(0) = (worldOrientation).w();
            dstOrientations.row(vtxIndex+offset)(1) = (worldOrientation).x();
            dstOrientations.row(vtxIndex+offset)(2) = (worldOrientation).y();
            dstOrientations.row(vtxIndex+offset)(3) = (worldOrientation).z();
        }
    }
}

// Retourne 6 plans : left, right, bottom, top, near, far
std::array<Plane, 6> extractFrustumPlanes(
    const Eigen::Matrix4f& projMat,
    const Eigen::Matrix4f& viewModelMat)
{
    std::array<Plane, 6> planes;

    Eigen::Matrix4f clipMat = projMat * viewModelMat; // colonne-major convention Eigen

    // Pour simplifier
    auto row = [&](int i){ return clipMat.row(i); };

    // Left
    planes[0].normal = (row(3) + row(0)).head<3>();
    planes[0].d = (row(3) + row(0))(3);
    // Right
    planes[1].normal = (row(3) - row(0)).head<3>();
    planes[1].d = (row(3) - row(0))(3);
    // Bottom
    planes[2].normal = (row(3) + row(1)).head<3>();
    planes[2].d = (row(3) + row(1))(3);
    // Top
    planes[3].normal = (row(3) - row(1)).head<3>();
    planes[3].d = (row(3) - row(1))(3);
    // Near
    planes[4].normal = (row(3) + row(2)).head<3>();
    planes[4].d = (row(3) + row(2))(3);
    // Far
    planes[5].normal = (row(3) - row(2)).head<3>();
    planes[5].d = (row(3) - row(2))(3);

    // Normalisation
    for(auto& p : planes){
        float len = p.normal.norm();
        p.normal /= len;
        p.d /= len;
    }

    return planes;
}

bool isSphereInsideFrustum(const std::array<Plane,6>& planes,
                           const Eigen::Vector3f& center,
                           float radius)
{
    for(const auto& p : planes){
        if (p.normal.dot(center) + p.d + radius < 0.0f)
            return false; // complètement en dehors
    }
    return true; // intersecte ou à l’intérieur
}

void generatePlaneMesh(const Plane& plane, std::vector<sofa::type::Vec3>& outVertices)
{
    Eigen::Vector3f pointOnPlane = plane.normal * (-plane.d / plane.normal.dot(plane.normal));
    sofa::type::Vec3 pt = sofa::type::Vec3(pointOnPlane.data());

    // Trouve deux vecteurs orthogonaux au plan
    Eigen::Vector3f u = plane.normal.cross(Eigen::Vector3f(0,1,0));
    if(u.norm() < 0.1f) u = plane.normal.cross(Eigen::Vector3f(1,0,0));
    u = u.normalized();
    Eigen::Vector3f v = plane.normal.cross(u).normalized();

    float size = 10.0f; // taille du quad

    // 4 coins
    outVertices.push_back(pt + sofa::type::Vec3(Eigen::Vector3f(size*(u+v)).data()));
    outVertices.push_back(pt + sofa::type::Vec3(Eigen::Vector3f(size*(u-v)).data()));
    outVertices.push_back(pt + sofa::type::Vec3(Eigen::Vector3f(size*(-u-v)).data()));
    outVertices.push_back(pt + sofa::type::Vec3(Eigen::Vector3f(size*(-u+v)).data()));
}

void PointCloudRenderer::drawTransparent(const sofa::core::visual::VisualParams* vparams)
{
    // don't draw if specified not to do so in the user interface
    if (!vparams->displayFlags().getShowVisualModels())
        return;

    // don't draw if this component is specifically configured to be disabled
    if (!d_enable.getValue())
        return;

    // don't draw if the component is not in valid state
    if( d_componentState.getValue() == sofa::core::objectmodel::ComponentState::Invalid )
        return;

    const auto stateLifeCycle = vparams->drawTool()->makeStateLifeCycle();

    if (vparams->displayFlags().getShowWireFrame())
    {
        vparams->drawTool()->setPolygonMode(0, true);
    }

    doDrawTransparentVisual(vparams);
}

void PointCloudRenderer::doDrawTransparentVisual(const sofa::core::visual::VisualParams* vparams)
{
    SCOPED_TIMER("PointCloud::doDrawVisual");

    auto viewport = vparams->viewport();

    Eigen::Matrix4f projmat;
    Eigen::Matrix4f viewmat;
    Eigen::Matrix4d dprojmat;
    Eigen::Matrix4d dviewmat;

    // If there is no camera, then we cannot draw the scene.
    if(!l_camera)
        return;

    // Aggregate the geometries by traversing the scene tree
    auto visualModels = l_targetNode->getTreeObjects<sofa::pointcloud::components::PointCloudVisualModel>();
    msg_info() << "Found " << visualModels.size() << " gaussian splats visual models.";

    std::vector<std::tuple<int,int>> updatesBufferParts;
    {
        SCOPED_TIMER("PointCloud::doDrawVisual::sceneParsing");
        for(auto visual : visualModels)
        {
            visual->updateVisual(vparams);
            if(!visual->isComponentStateValid()){
                continue;
            }

            if(!visual->l_geometry->data){
                continue;
            }

            auto scale = visual->d_uniformScale.getValue();
            //auto& referenceFrames = visual->d_initFrames.getValue();
            //auto& localToGlobalFrames = visual->localToGlobalFrames;

            //auto frames = helper::getReadAccessor(visual->d_frames);
            //auto frameIndices = helper::getReadAccessor(visual->d_frameIndices);

            if(!dataCache.contains(visual)){
                int offset = renderingData.xyz.rows();
                int beginIndex = renderingData.size();
                int size = visual->l_geometry->data->xyz.rows()*(3+4+3+1+visual->l_geometry->data->sh_dim());
                dataCache[visual] = std::make_tuple(beginIndex, size);

                //append(renderingData.xyz, renderingData.rot, visual->d_poses.getValue());
                append(renderingData.xyz, visual->l_geometry->data->xyz);
                append(renderingData.sh, visual->l_geometry->data->sh);
                append(renderingData.opacity, visual->l_geometry->data->opacity);
                append(renderingData.scale, visual->l_geometry->data->scale);
                append(renderingData.rot, visual->l_geometry->data->rot);

                msg_info() << "Batching a new data set " << visual->getPathName() << msgendl
                           << "         data set offset & size " << beginIndex << ", " << size;
                updatesBufferParts.push_back({offset,size});
                continue;
            }

            if(visual->d_isStaticModel.getValue())
                continue;

            auto [offset, size] = dataCache[visual];

            update(renderingData.xyz, renderingData.rot, visual->d_poses.getValue(), offset);

            msg_info() << "Updating point clouds from " << visual->getPathName() << msgendl
                       << "         data set offset & size " << offset << ", " << size;
            updatesBufferParts.push_back({offset,size});
        }
    }
    msg_info() << "  total number of splats to render: " << renderingData.size() << " splats ";

    // In case there is not rendering data, then just exit
    if(renderingData.size()==0)
        return;

    // Here we have geometries to draw and a camera that look at it.
    // We first send the camera parameters to the gl rendering backend, then the geometries.
    auto c = l_camera->getPosition();
    Eigen::Vector3f cam_pos {(float)c[0],(float)c[1],(float)c[2]};

    vparams->getModelViewMatrix(dviewmat.data());
    vparams->getProjectionMatrix(dprojmat.data());

    projmat = dprojmat.cast<float>();
    viewmat = dviewmat.cast<float>();

    float fov = l_camera->getFieldOfView();
    float tanHalfFov = tan((fov / 180.0 * M_PI) / 2.0f);
    float aspect = static_cast<float>(viewport[2]) / viewport[3];
    Eigen::Vector2f tanxy (aspect * tanHalfFov, tanHalfFov);
    float focal = static_cast<float>(viewport[3]) / (tan((fov / 180.0f * M_PI) / 2.0f) * 2.0f);

    auto mode = d_renderMode.getValue().getSelectedId();

    clipPlanes = extractFrustumPlanes(projmat, viewmat);

    defaulttype::Rigid3Types::Coord type;
    {
        SCOPED_TIMER("PointCloud::doDrawVisual::renderingSetupUp");

        vparams->drawTool()->pushMatrix();
        float glTransform[16];
        type.writeOpenGlMatrix ( glTransform );
        Eigen::Matrix4f transform {glTransform };

        shader.TurnOn();
        int max_sh_dim = 48;

        shader.SetMatrix4(shader.GetVariable("projmat"), 1, GL_FALSE, projmat.data());
        shader.SetMatrix4(shader.GetVariable("viewmat"), 1, GL_FALSE, viewmat.data());
        shader.SetFloatVector3(shader.GetVariable("cam_pos"), 1, cam_pos.data());
        shader.SetFloatVector2(shader.GetVariable("tanxy"), 1, tanxy.data());
        shader.SetFloat(shader.GetVariable("focal"), focal);
        shader.SetInt(shader.GetVariable("max_sh_dim"), max_sh_dim);
        shader.SetInt(shader.GetVariable("render_mod"), mode);
    }

    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    static bool firstTime = true;
    if(firstTime)
    {
        firstTime = false;
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::SCALE]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, renderingData.scale.rows() * sizeof(float) * 3, renderingData.scale.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, _ssbo_splat[SplatProperty::SCALE]);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::OPACITY]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, renderingData.opacity.rows() * sizeof(float), renderingData.opacity.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 4, _ssbo_splat[SplatProperty::OPACITY]);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        auto buffer = renderingData.flat_sh();
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::SPHERICAL_HARMONICS]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, buffer.size()*sizeof(float), buffer.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 5, _ssbo_splat[SplatProperty::SPHERICAL_HARMONICS]);
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
        indices = range(renderingData.size());

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::POSITION]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, renderingData.xyz.rows() * sizeof(float) * 3, renderingData.xyz.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, _ssbo_splat[SplatProperty::POSITION]);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::ROTATION]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, renderingData.rot.rows() * sizeof(float) * 4, renderingData.rot.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, _ssbo_splat[SplatProperty::ROTATION]);
    }

    if(updatesBufferParts.size())
    {
        SCOPED_TIMER("PointCloud::doDrawVisual::bufferUpdate POSITION");
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::POSITION]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, renderingData.xyz.rows() * sizeof(float) * 3, renderingData.xyz.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, _ssbo_splat[SplatProperty::POSITION]);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::ROTATION]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, renderingData.rot.rows() * sizeof(float) * 4, renderingData.rot.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, _ssbo_splat[SplatProperty::ROTATION]);
    }

    if(depths.size()!=indices.size()){
        SCOPED_TIMER("PointCloud::doDrawVisual::bufferUpdate INDEX");
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::INDEX]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, indices.size() * sizeof(int), indices.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, _ssbo_splat[SplatProperty::INDEX]);

        depths.resize(indices.size());
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::DEPTHS]);
        glBufferData(GL_SHADER_STORAGE_BUFFER, depths.size() * sizeof(float), depths.data(), GL_DYNAMIC_DRAW);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 6, _ssbo_splat[SplatProperty::DEPTHS]);
    }

    int splatsToDraw = 0;
    if(renderingData.size()==0)
    {
        std::cout << "JE NE VEUX PLUS: " << renderingData.size() << std::endl;
        return;
    }

    {
        SCOPED_TIMER("PointCloud::doDrawVisual::splatSorting");

        if(d_withCuda.getValue())
        {
            splatsToDraw = PointCloudRendererBackend::transform_and_sort_cuda(
                clipPlanes,
                viewmat, interop_positions, interop_depths, interop_indices, renderingData.size());
        }else
        {
            std::vector<int> selectedIndices;
            {

                SCOPED_TIMER("PointCloud::doDrawVisual::planeClipping");
                // Plane clipping
                for(auto indice : indices )
                {
                    if(isSphereInsideFrustum(clipPlanes, renderingData.xyz.row(indice), 0.05))
                    {
                        selectedIndices.push_back(indice);
                    }
                }
            }
            PointCloudRendererBackend::transform_and_sort_cpu(viewmat, renderingData.xyz,
                                                              depths, selectedIndices);

            glBindBuffer(GL_SHADER_STORAGE_BUFFER, _ssbo_splat[SplatProperty::INDEX]);
            glBufferData(GL_SHADER_STORAGE_BUFFER,  selectedIndices.size() * sizeof(int),  selectedIndices.data(), GL_DYNAMIC_DRAW);
            glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, _ssbo_splat[SplatProperty::INDEX]);
            splatsToDraw=selectedIndices.size();
        }
    }

    {
        SCOPED_TIMER("PointCloud::doDrawVisual::splatRendering");
        glBindBuffer(GL_ARRAY_BUFFER, _vbo);
        glBindVertexArray(_vao);

        glDrawArraysInstanced(GL_POINTS, 0, 1, splatsToDraw);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindVertexArray(0);
    }
    msg_info() << "Rendering "<< splatsToDraw << "/" << renderingData.size() << " splats.";

    shader.TurnOff();

    glEnable(GL_CULL_FACE);

    vparams->drawTool()->popMatrix();
}


}
