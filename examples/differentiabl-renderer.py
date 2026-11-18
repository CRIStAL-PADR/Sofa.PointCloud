from ast import arguments
from email.mime import image
import math
from litegs_render_custom import make_camera
from splib3 import animation  # Il faut installer la STLIB3
import Sofa
import miniskinning

import torch
import numpy as np
import litegs
import PIL

def check_visibility(xyz, scale, rot, opacity, view_matrix, proj_matrix, H, W):
    from litegs.utils import wrapper
    with torch.no_grad():
        pad = torch.ones((1, xyz.shape[-1]), dtype=xyz.dtype, device=xyz.device)
        xyz4 = torch.cat((xyz, pad), dim=0)  
        print(f"Late camera: {view_matrix.shape} {view_matrix} projection {proj_matrix.shape} {proj_matrix}")                                 # [4,N]
        view_pos, ndc = wrapper.MVPTransform.apply(xyz4, view_matrix, proj_matrix, None)
        view_depth = view_pos[:, 2, :]                                        # meme critere que render(): view_pos.z > 0.2 (camera regarde +z)
        T = wrapper.CreateTransformMatrix.call_fused(scale.exp(), torch.nn.functional.normalize(rot, dim=0), None)
        J = wrapper.CreateRaySpaceTransformMatrix.call_fused(view_pos, proj_matrix, (H, W), None)
        cov2d = wrapper.CreateCov2dDirectly.call_fused(J, view_matrix, T, None)
        _, _, inv_cov2d = wrapper.EighAndInverse2x2Matrix.call_fused(cov2d, None)
        op = opacity.sigmoid()[0]                                             # [N]

        c_ndc   = (ndc[0, 0] >= -1.3) & (ndc[0, 0] <= 1.3) & (ndc[0, 1] >= -1.3) & (ndc[0, 1] <= 1.3)
        c_depth = view_depth[0] > 0.2
        c_op    = op >= 1.0 / 255
        con_x, con_y, con_z = inv_cov2d[0, 0, 0], inv_cov2d[0, 0, 1], inv_cov2d[0, 1, 1]
        disc = con_y * con_y - con_x * con_z
        c_cov   = (con_x > 0) & (con_z > 0) & (disc < 0)
        visible = c_ndc & c_depth & c_op & c_cov

        N = xyz.shape[-1]
        print(f"visibilite sur N={N} points:")
        print(f"  point: ")
        print(f"    xyz={xyz}, shape={xyz.shape}")
        print(f"    xyz4={xyz4} shape={xyz4.shape}")
        print(f"    view_pos={view_pos}, shape={view_pos.shape}")
        print(f"    ndc[0,:,0]={ndc[0, :, 0].tolist()}")
        print(f"  ndc.x/y dans [-1.3,1.3] : {c_ndc.sum().item():6d}   (ndc.x range [{ndc[0,0].min():.2f},{ndc[0,0].max():.2f}], ndc.y range [{ndc[0,1].min():.2f},{ndc[0,1].max():.2f}])")
        print(f"  view_depth > 0.2        : {c_depth.sum().item():6d}   (view_depth = view_pos.z, range [{view_depth.min():.3f},{view_depth.max():.3f}] -> camera regarde +z en view space)")
        print(f"  sigmoid(opacity)>=1/255 : {c_op.sum().item():6d}")
        print(f"  inv_cov2d def. positive : {c_cov.sum().item():6d}")
        print(f"  => visibles avant bbox  : {visible.sum().item():6d}")
        return visible


class SofaPipelineParams:
    cluster_size = 0
    tile_size = (8, 16)
    sparse_grad = False
    device_preload = True
    enable_transmitance = False
    enable_depth = False
    input_color_type = 'color'

# A controller to render the point cloud using LiteGS api and saving the result in a png file. 
# The controller is called at each frame.
class PointCloudDifferentiableRenderer(Sofa.Core.Controller):
    def __init__(self, camera, object, *args, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.camera = camera
        self.object = object
        self.device = "cuda" if torch.cuda.is_available() else "cpu"

    def to_tensor(self, array):
        array = np.ascontiguousarray(np.copy(array), dtype=np.float32)
        return torch.from_numpy(array).to(self.device)

    def onAnimateEndEvent(self, event):
        # Get the renderer and the camera
        camera = self.camera

        mvM = camera.modelViewMatrix
        pM = camera.projectionMatrix

        print(dir(camera))

        view_matrix = self.to_tensor(mvM.value.reshape(1, 4, 4))
        proj_matrix = self.to_tensor(pM.value.reshape(1, 4, 4))
        print("modelviewMatrix SOFA: ", mvM.value, "version torch pour litegs: ", view_matrix)
        print("projectionMatrix SOFA: ", pM.value, "version torch pour litegs: ", proj_matrix)

        self.xyz = self.to_tensor(self.object.positions.value).T.contiguous()
        self.scale = self.to_tensor(self.object.scales.value).T.contiguous()
        self.rotation = self.to_tensor(self.object.orientations.value).T.contiguous()
        self.opacity = self.to_tensor(self.object.opacities.value).T.reshape(1, -1).contiguous()
        self.sh = self.to_tensor(self.object.sphericalHarmonics.value).T.contiguous()

        norms = torch.linalg.norm(self.rotation, dim=0)
        print("Quaternion norms:", norms)

        # Normalisation avec remplacement des quaternions nuls par l'identité
        invalid = norms < 1e-8

        self.rotation[:, invalid] = torch.tensor(
            [1., 0., 0., 0.],
            device=self.rotation.device,
            dtype=self.rotation.dtype
        ).unsqueeze(1)

        self.rotation = torch.nn.functional.normalize(self.rotation, p=2, dim=0)

        print("SOFA PointCloud model")
        print("Positions:", self.xyz, "vs", self.object.positions.value)
        print("Scale", self.scale, "vs", self.object.scales.value)
        print("Rotation:", self.rotation, "vs", self.object.orientations.value)
        print("Opacity:", self.opacity, "vs", self.object.opacities.value)
        print("Spherical Harmonics:", self.sh, "vs", self.object.sphericalHarmonics.value)

        print("SOFA ModelView:")
        print(mvM.value.reshape(4, 4))

        print("SOFA Projection:")
        print(pM.value.reshape(4, 4))

        import litegs_fused
        H, W = 1080, 1920
        R = np.eye(3, dtype=np.float32)   # rotation identite 3x3 — PAS [0,0,0] : V_col[:3,:3] = R le remplirait de zeros par broadcasting
        # Camera au point monde (0,0,-5) qui regarde vers +z : avec R=I et t=[0,0,5],
        # le centre camera C = -R^T t = (0,0,-5) et view_pos = w - C, donc la scene
        # autour de l'origine a view_pos.z = z + 5 > 0.2 (convention LiteGS : +z devant).
        t = np.array([0, 0, 5], dtype=np.float32)
        view_matrix, proj_matrix = make_camera(R, t, fx=1500, fy=1500, W=W, H=H)

        quat = np.array([1., 0., 0., 0.], dtype=np.float32)        # quaternion identite (r,x,y,z), car R = I
        view_params = torch.tensor(np.concatenate([quat, t])[None], dtype=torch.float32, device="cuda")  # [1,7]
        recp_tan_half_fov_x = torch.tensor([1500.0 / (W * 0.5)], dtype=torch.float32, device="cuda")      # [1] = 1.5625
        fused_view, fused_proj, fused_viewproj, fused_frustum = litegs_fused.create_viewproj_forward(view_params, recp_tan_half_fov_x, H, W, 0.01, 100.0)
        print("create_viewproj_forward view[0] =\n", fused_view[0].cpu().numpy())   # +5 attendu en [3,2] (convention row-vector)
        print("create_viewproj_forward proj[0] =\n", fused_proj[0].cpu().numpy())   # 1.5625 en [0,0], 1.0 en [2,3] (w_clip = z_view)
        
        print("view_matrix[0] =\n", view_matrix[0].cpu().numpy())   # +5 attendu en position [3,2]
        print("proj_matrix[0] =\n", proj_matrix[0].cpu().numpy())   # 1.0 attendu en [2,3] (w_clip = z_view)

        view_matrix = fused_view
        proj_matrix = fused_proj 

        print("2 view_matrix[0] =\n", view_matrix)   # +5 atten]
        print("2 proj_matrix[0] =\n", proj_matrix)   # 1.0 attendu en [2,3] (w_clip = z_view)


        print("LiteGS View:")
        print(view_matrix)

        print("LiteGS Projection:")
        print(proj_matrix)

        # Conversion du repère caméra
        #flip_z = torch.eye(4, device="cuda", dtype=torch.float32)
        #flip_z[2, 2] = -1.0
        #view_matrix = flip_z.unsqueeze(0) @ view_matrix

        pp = SofaPipelineParams()
        print("SOFA sh:", self.sh.shape)

        # Réorganisation : le container SOFA stocke sphericalHarmonics en [N, 48] avec
        # colonne = 3*coeff + canal (f_dc_0..2 en cols 0..2, puis f_rest intercalés R,G,B
        # par coefficient, cf. PointCloudContainer.cpp). LiteGS attend [canal, coeff, N] :
        # on reshape donc en (16, 3, N) — PAS (3, 16, N) — puis on permute.
        sh = self.sh.reshape(16, 3, -1).permute(1, 0, 2).contiguous()  # [3, 16, N]

        # SH degré 0
        sh0 = sh[:, 0:1, :].permute(1, 0, 2).contiguous() # [1, 3, N]

        # SH degrés 1 à 3
        sh_rest = sh[:, 1:16, :].permute(1, 0, 2).contiguous()  # [15, 3, N]

        dirs = torch.zeros((1, 3, sh0.shape[-1]), device="cuda")
        dirs[:, 2, :] = 1.0

        #def check_visibility(xyz, scale, rot, opacity, view_matrix, proj_matrix, H, W):
        check_visibility(xyz=self.xyz, scale=self.scale, rot=self.rotation, opacity=self.opacity, view_matrix=view_matrix, proj_matrix=proj_matrix, H=H, W=W)

        pad = torch.ones((1, self.xyz.shape[-1]), dtype=self.xyz.dtype, device=self.xyz.device)    
        self.xyz = torch.cat((self.xyz, pad), dim=0)  

        self.rgb = litegs.utils.wrapper.SphericalHarmonicToRGB.call_fused(0, sh0, sh_rest, dirs)
        print("LiteGS RGB:", self.rgb.shape, self.rgb)
        img, transmitance, depth, normal, primitive_visible = litegs.render.render(view_matrix, proj_matrix, self.xyz, self.scale, self.rotation, self.rgb, self.opacity, 
                      valid_length=None, feedback_binning_allocate_size=None, idx_tensor=None, 
                      actived_sh_degree=0, output_shape=(600, 800), pp=pp)
        
        print("Rendered image shape:", img)
        image = img[0].detach().cpu().permute(1, 2, 0)

        # Float [0,1] -> uint8 [0,255]
        image = (image.clamp(0, 1) * 255).byte().numpy()

        PIL.Image.fromarray(image).save("sofa_litegs_render.png")

def createScene(rootNode):
    rootNode.addObject(animation.AnimationManager(rootNode))
    rootNode.addObject("RequiredPlugin", pluginName="Sofa.PointCloud")

    rootNode.addObject("InteractiveCamera", name="camera")
    rootNode.addObject('PointCloudRenderer', name='renderer', camera=rootNode.camera.linkpath)

    # Add a mechanical object to the deformable node
    mechanicalObject = rootNode.addObject('MechanicalObject', name='mechObj', 
                           
                                          template='Rigid3d', position=[[i/10-0.5, 0, 0, 0,0,0,1] for i in range(0,10)])
    mechanicalObject.showObject = True

    visual = rootNode.addChild('visual')
    #visual.addObject("PointCloudContainer", filename="assets/debug2.ply", name="container")
    visual.addObject("PointCloudContainer", filename="splats/spot.ply", name="container")
        
    visual.addObject('PointCloudPoseExtractor', input='@./container', name='extractor')
    visual.addObject('MechanicalObject', template='Rigid3d', name='state', position='@./extractor.poses', rest_position="@./extractor.poses")

    skin = visual.addChild('skin')
    s = miniskinning.Skinning(target=mechanicalObject, container=visual.container)
    skin.addObject("PointCloudVisualModel", name="pc", geometry=visual.container.linkpath, poses=visual.state.position.linkpath)
    skin.addObject("RigidMappingSE3", input="@../../mechObj", output="@../state", frameIndices=s.indices.linkpath)

    #rootNode.pc.frames.setParent(rootNode.mechObj.position)
    #rootNode.pc.initFrames.setParent(rootNode.mechObj.position)
    #rootNode.pc.frameIndices.setParent(skin.indices)
    
    rootNode.addObject(PointCloudDifferentiableRenderer(camera=rootNode.camera, object=rootNode.visual.container))

    def my_animation(target, factor):
        with target.position.writeableArray() as w:
            for i in range(len(w)):
                w[i][0] = 0.1 * i
                w[i][1] = math.cos(factor*i) * 0.1 
                                   
        print("HELLO")

    animation.animate(my_animation, {"target" : rootNode.mechObj}, mode="pingpong", duration=1)

