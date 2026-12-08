"""Implementation of an identity mapping in python"""
# coding: utf8
import Sofa
import miniskinning
import numpy as np
import torch
import litegs
import PIL

class SofaPipelineParams:
    cluster_size = 0
    tile_size = (8, 16)
    sparse_grad = False
    device_preload = True
    enable_transmitance = False
    enable_depth = False
    input_color_type = 'color'

class RenderingController(Sofa.Core.Controller):
    def __init__(self, *args, **kwargs):
        Sofa.Core.Controller.__init__(self,*args,**kwargs)

    def onEven(self, event):
        print("EVENT ", event)

class DifferentiableRenderingMapping(Sofa.Core.Mapping_Rigid3d_Vec1d):
    """Implementation of a gaussian splat renderer and use it to make iamge based constraints. 
       Instead of mapping to image state... integrate the loss function into it 
    """
    def __init__(self, camera, object, *args, **kwargs):
        print("INIT")
        ## This is just an ugly trick to transform pointer to object into sofa linkpath. 
        for k,v in kwargs.items():
            if k == "input":
                kwargs[k] = v.linkpath
            elif k == "output":
                kwargs[k] = v.linkpath

        #print(f"Input is {input.getPathName()} with {input.position.value}")
        #print(f"Output is [ {output.getPathName()} with {output.position.value}")

        Sofa.Core.Mapping_Rigid3d_Vec1d.__init__(self, *args, **kwargs)
        self.camera = camera
        self.object = object
        self.device = "cuda"
        self.doRender = False

    def to_tensor(self, array):
        array = np.ascontiguousarray(np.copy(array), dtype=np.float32)
        return torch.from_numpy(array).to(self.device)

    def render(self, positions):
        # Get the renderer and the camera
        camera = self.camera
        H, W = camera.heightViewport.value, camera.widthViewport.value
        mvM = camera.modelViewMatrix
        pM = camera.projectionMatrix

        if np.all(np.isclose(pM.value, 0)):
            return -1, ""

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

        self.xyz = self.to_tensor(self.object.positions.value).T.contiguous().requires_grad_(False)
        self.scale = self.to_tensor(self.object.scales.value).T.contiguous()
        self.rotation = self.to_tensor(self.object.orientations.value).T.contiguous().requires_grad_(False)
        self.opacity = self.to_tensor(self.object.opacities.value).T.reshape(1, -1).contiguous()
        self.sh = self.to_tensor(self.object.sphericalHarmonics.value).T.contiguous()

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
        
        image, transmitance, depth, normal, primitive_visible = litegs.render.render(view_matrix, proj_matrix, xyz4, self.scale, self.rotation, self.rgb, self.opacity, 
                      valid_length=None, feedback_binning_allocate_size=None, idx_tensor=None, 
                      actived_sh_degree=0, output_shape=(H, W), pp=pp)
        
        image = image[0].detach().cpu().permute(1, 2, 0)
                
        # Float [0,1] -> uint8 [0,255]
        image = (image.clamp(0, 1) * 255).byte().numpy()
        
        # Inverse l'image haut/bas et gauche/droite pour correspondre à l'affichage SOFA/OpenGL
        image = image[..., ::-1, :]
        PIL.Image.fromarray(image).save("sofa_litegs_render.png")
        
        0.0, "sofa_litegs_render.png"

    def apply(self, m, outCoord, inCoord):
        """Convert inCoord to outCoord, the renderer takes rigid3 positions of the splats and map that into the loss space"""
        
        if self.doRender:
            print(f"Apply mapping from: {inCoord.getPathName()} to: {outCoord.getPathName()}")
            r = self.render(outCoord)

            print(f"RENDER RESULT IS {r}")

        #with outCoord.writeableArray() as wa:
        #    wa[:] = 1.0

    def applyJ(self, m, outDeriv, inDeriv):
        print("PYTHON() APPLY-J(F)", outDeriv, inDeriv)

    def applyJT(self, m, outDeriv, inDeriv):
        print("PYTHON() APPLY-JT(F)", outDeriv, inDeriv)

    def applyConstraintsJT(self, m, outDeriv, inDeriv):
        print("PYTHON() APPLY-JT(F) for constraints, data are [⋱]", m, outDeriv, inDeriv)
        print("Constraints ", inDeriv.value)

def BasicGSModel():
    ######### OBJECT #####################
    o = Sofa.Core.Node("BasicGSModel")

    c = o.addObject("MechanicalObject", name="mechanical", template="Rigid3d", position=[[0.0,0.0,0.0,0.0,0.0,0.0,1.0]])
    c.showObject = True
    c.showColor = [1.0,0.0,0.0,1.0]
    c.drawMode = 1
    o.addObject("UniformMass", name="mass", totalMass=1.0)

    o.addChild("visual")
    o.visual.addObject("PointCloudContainer", name="container", filename="assets/debug2.ply")
    o.visual.addObject('PointCloudPoseExtractor', input='@./container', name='extractor')    
    o.visual.addObject('MechanicalObject', template='Rigid3d', name='state', position='@./extractor.poses', rest_position="@./extractor.poses")

    # Connect the GS poses to the driving "simulated" poses using explicit indices generated by the miniskinning. 
    s = miniskinning.Skinning(target=o.mechanical, container=o.visual.container)
    o.visual.addObject("RigidMappingSE3", input="@../mechanical", output="@./state", frameIndices=s.indices.linkpath)

    # Do the rendering.  
    o.visual.addObject("PointCloudVisualModel", name="pc", geometry=o.visual.container.linkpath, poses=o.visual.state.position.linkpath)
    o.init()
    return o 

def createScene(root):
        root.addObject("RequiredPlugin", pluginName=["Sofa.GL.Component",
                                                     "Sofa.Component.ODESolver.Backward",
                                                     "Sofa.Component.LinearSolver.Direct",
                                                     "Sofa.Component.LinearSolver.Iterative",
                                                     "Sofa.Component.Mass",
                                                     "Sofa.Component.StateContainer",
                                                     "Sofa.Component.Visual",
                                                     "Sofa.PointCloud"
                                                      ])

        root.addObject("LineAxis")
        root.addObject("DefaultAnimationLoop", name="loop")

        root.addObject("InteractiveCamera", name="camera")
        root.addObject('PointCloudRenderer', name='renderer', camera=root.camera.linkpath)

        root.addChild("Modelling")
        root.Modelling.addChild(BasicGSModel())

        root.addChild("Rendering")
        root.Rendering.addObject("MechanicalObject", name="loss", template="Vec1d", position=[0.0])
        
        root.Rendering.addObject( DifferentiableRenderingMapping(name="renderer", 
                                                                   camera=root.camera, object=root.Modelling.BasicGSModel.visual.container, 
                                                                   input=root.Modelling.BasicGSModel.visual.state, output=root.Rendering.loss) )
        
        root.Rendering.addObject(RenderingController())


        root.addChild("Simulation")
        root.Simulation.addObject("EulerImplicitSolver")
        root.Simulation.addObject("CGLinearSolver", tolerance=1e-12, threshold=1e-12, iterations=25)
        root.Simulation.addChild(root.Modelling)

        return root

