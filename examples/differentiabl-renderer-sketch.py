from ast import arguments
from email.mime import image
import math

import fused_ssim
from splib3 import animation  # Il faut installer la STLIB3
import Sofa
import miniskinning


import torch
from torch import nn
import numpy as np
import litegs
from fused_ssim import fused_ssim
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


def optimize(renderer, colors, target_image, num_iterations=1000, lr=1e-2, device="cuda"):
    import torch.optim as optim
    target_image = target_image.to(device)

    #colors_model = GaussianColors(colors.shape[1]).to(device)
    colors_model = nn.Parameter(torch.rand(1, 3, 3, device="cuda"))

    print("COLOR ARE ", colors_model.shape, colors.shape)

    optimizer = optim.Adam([colors_model], lr=lr)
    for iteration in range(num_iterations):
        optimizer.zero_grad()

        # Couleurs optimisées
        #colors = colors_model()

        # Rendu différentiable
        print("Rendering with colors:", colors_model)
        rendered_image = renderer(colors_model)
                
        # Fonction de perte
        loss = torch.nn.functional.mse_loss(rendered_image, target_image)

        # Backpropagation
        loss.backward()
        optimizer.step()

        image = rendered_image[0].detach().cpu().permute(1, 2, 0)
        
        # Float [0,1] -> uint8 [0,255]
        image = (image.clamp(0, 1) * 255).byte().numpy()

        # Inverse l'image haut/bas et gauche/droite pour correspondre à l'affichage SOFA/OpenGL
        image = image[..., ::-1, :]
        PIL.Image.fromarray(image).save("last-renderer.png")


        if iteration % 50 == 0:
            print(
                f"Iteration {iteration}: "
                f"Loss = {loss.item():.6f}"
            )

    return rendered_image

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

        # Matrices SOFA -> LiteGS (version lisible).
        # SOFA/OpenGL regarde -z (w_clip = -z_view) ; LiteGS attend +z devant (w_clip = z_view).
        # F = diag(1,-1,-1,1) est sa propre inverse (F @ F = I). En "column-vector" :
        #   V_lg = F @ V_gl   et   P_lg = P_gl @ F
        # -> ndc identique a SOFA, mais z_view > 0 devant la camera (criteres de visibilite LiteGS).
        # Le .so LiteGS travaille en row-vector (layout "transposed") : on transpose (.T).
        F = np.diag([1., -1., -1., 1.]).astype(np.float32)
        V_gl = np.asarray(mvM.value, dtype=np.float32).reshape(4, 4)
        P_gl = np.asarray(pM.value, dtype=np.float32).reshape(4, 4)
        print("modelviewMatrix SOFA (V_gl) =\n", V_gl)
        print("projectionMatrix SOFA (P_gl) =\n", P_gl)
        view_matrix = self.to_tensor((F @ V_gl).T[None])   # [1,4,4]
        proj_matrix = self.to_tensor((P_gl @ F).T[None])   # [1,4,4]
        proj_matrix[:, 2, 3] = -proj_matrix[:, 2, 3]  # LiteGS attend P[2,2] > 0 pour z_view > 0 devant la camera
        print("view_matrix LiteGS =\n", view_matrix)
        print("proj_matrix LiteGS =\n", proj_matrix)

        self.xyz = self.to_tensor(self.object.positions.value).T.contiguous().requires_grad_(True)
        self.scale = self.to_tensor(self.object.scales.value).T.contiguous()
        self.rotation = self.to_tensor(self.object.orientations.value).T.contiguous().requires_grad_(True)
        self.opacity = self.to_tensor(self.object.opacities.value).T.reshape(1, -1).contiguous()
        self.sh = self.to_tensor(self.object.sphericalHarmonics.value).T.contiguous()

        #norms = torch.linalg.norm(self.rotation, dim=0)
        
        # Normalisation avec remplacement des quaternions nuls par l'identité
        #invalid = norms < 1e-8

        #self.rotation[:, invalid] = torch.tensor(
        #    [1., 0., 0., 0.],
        #    device=self.rotation.device,
        #    dtype=self.rotation.dtype
        #).unsqueeze(1)

        #self.rotation = torch.nn.functional.normalize(self.rotation, p=2, dim=0)
        H, W = camera.heightViewport.value, camera.widthViewport.value

        pp = SofaPipelineParams()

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

        pad = torch.ones((1, self.xyz.shape[-1]), dtype=self.xyz.dtype, device=self.xyz.device)    
        xyz4 = torch.cat((self.xyz, pad), dim=0)  

        self.rgb = litegs.utils.wrapper.SphericalHarmonicToRGB.call_fused(0, sh0, sh_rest, dirs)
        self.rgb.requires_grad_(True)

        def renderer_func(rgb):
                img, transmitance, depth, normal, primitive_visible = litegs.render.render(view_matrix, proj_matrix, xyz4, self.scale, self.rotation, rgb, self.opacity, 
                      valid_length=None, feedback_binning_allocate_size=None, idx_tensor=None, 
                      actived_sh_degree=0, output_shape=(H, W), pp=pp)
                return img

        print("Rendering with initial colors shape:", self.rgb.shape, self.rgb)
        ref = torch.from_numpy(np.asarray(PIL.Image.open("reference_debug.png"), dtype=np.float32) / 255.0).permute(2, 0, 1)[None].to("cuda")               
        #ref = ref[..., ::-1, :]
        
        img = optimize(renderer_func, self.rgb, ref)

        image = img[0].detach().cpu().permute(1, 2, 0)
        
        # Float [0,1] -> uint8 [0,255]
        image = (image.clamp(0, 1) * 255).byte().numpy()

        # Inverse l'image haut/bas et gauche/droite pour correspondre à l'affichage SOFA/OpenGL
        image = image[..., ::-1, :]
        PIL.Image.fromarray(image).save("sofa_litegs_render.png")

        #ref = torch.from_numpy(np.asarray(PIL.Image.open("sofa_litegs_render.png"), dtype=np.float32) / 255.0).permute(2, 0, 1)[None].to("cuda")
        #ref = torch.ones_like(img)
        #print(ref.shape, img.shape)
        #ssim = torch.nn.functional.l1_loss(img[0], ref[0])
        #ssim.backward()
        #print(f"SSIM loss = {ssim.item()}")
        #print(f"grad xyz = {self.xyz.grad.shape} {self.xyz.grad} ")
        #print(f"grad rotation = {self.rotation.grad.shape} {self.rotation.grad} ")
        #print(f"grad rgb = {self.rgb.grad.shape} {self.rgb.grad} ")

def render(camera, object):
    class D:
        def __init__(self):
            self.shape = [1,2,3]
    return D()

class DifferentiableRenderingMapping(Sofa.Core.Controller):
    """Map a Sofa Gaussian Splat state to an image state"""
    def __init__(self, camera, object, input, output, *args, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.camera = camera
        self.object = object
        self.input = input
        self.output = output
        self.addData(name="map_shape", type="string", value="[]", help="The tensors dimmensions manipulated by the mapping")

    def onAnimateEndEvent(self, event):
        self.apply()

    def apply(self):
        """Map from splat 'state' to an image 'state'
        
           out = f(in) with f the rendering function
           f is non-linear function 
        """
        #self.map_shape.value = str([self.input.position.value.shape], ["X", "Y"])
        self.output.setImage(render(self.camera, self.object))

    def applyJ(self):
        """Map a small variation of the input (let's name it dx) to its corresponding small variation of the image space
           out = J . dx
        """
        pass 

    def applyJT(self):
        """Map back a gradient from an image space to splat state
           out += J^T . in 
           with 'in' the gradient in image space  
        """
        pass

class State(Sofa.Core.Controller):
    def __init__(self, *args, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.state = None
        self.type = "Image"
        self.addData(name="shape", type="string", value="[]", help="The tensors dimmensions of the state")

    def setImage(self, image):
        self.state = image

    def onAnimateEndEvent(self, event):
        if self.type == "Image":
            self.shape.value = str(self.state.shape) if self.state else "[]"
        if self.type == "vec1d":
            self.shape.value = str(self.state.shape) if self.state else "[]"


class ImageLossMapping(Sofa.Core.Controller):
    def __init__(self, input, output, *args, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.input = input
        self.output = output
        self.addData(name="map_shape", type="string", value="[]", help="The tensors dimmensions manipulated by the mapping")

    def apply(self, in_, out_):
        """Map from an image 'state' to a scalar value state"""
        pass

    def applyJ(self, in_, out_):
        """Map a small variation of the image to a variation of the loss"""
        pass 

    def applyJT(self, in_, out_):
        """Map back a gradient from the loss space to image space
           out += J^T . in 
        """
        pass

class EqualityConstraint(Sofa.Core.Controller):
    pass

class ImageConstraint(Sofa.Core.Controller):
    pass 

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
    geometry = visual.addChild("geometry")
    geometry.addObject("PointCloudContainer", filename="assets/debug2.ply", name="container")        
    geometry.addObject('PointCloudPoseExtractor', input='@./container', name='extractor')

    visual.addObject('MechanicalObject', template='Rigid3d', name='state', position='@./geometry/extractor.poses', rest_position="@./geometry/extractor.poses")

    s = miniskinning.Skinning(target=mechanicalObject, container=visual.geometry.container)
    visual.addObject("RigidMappingSE3", input="@../mechObj", output="@./state", frameIndices=s.indices.linkpath)
    visual.addObject("PointCloudVisualModel", name="pc", geometry=visual.geometry.container.linkpath, poses=visual.state.position.linkpath)

    rendering = visual.addChild("rendering")
    rendering.addObject(State(type="Image", name="image"))
    #rendering.addObject(DifferentiableRenderingMapping(name="renderer", 
    #                                                   camera=rootNode.camera, object=rootNode.visual.geometry.container, 
    #                                                   input=visual.state, output=rendering.image))
    
    #rendering.addObject(State(type="vec1d", name="loss"))
    #rendering.addObject(ImageLossMapping(name="l2norm", input=rendering.state, output=rendering.loss))

    def my_animation(target, factor):
        with target.position.writeableArray() as w:
            for i in range(len(w)):
                w[i][0] = 0.1 * i
                w[i][1] = math.cos(factor*i) * 0.1 
                                   
        print("HELLO")

    animation.animate(my_animation, {"target" : rootNode.mechObj}, mode="pingpong", duration=1)

