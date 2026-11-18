import Sofa


def createScene(node):
    node.addObject('RequiredPlugin', pluginName='Sofa.PointCloud')
    node.addObject("InteractiveCamera", name="camera")
    node.addObject("PointCloudRenderer", name="renderer", camera=node.camera.linkpath)

    object = node.addChild('object')
    object.addObject('MechanicalObject', template='Rigid3d', name='state', position=[[0, 0, 0, 0, 0, 0, 1]], showObject=True)
    object.addObject('UniformMass', totalMass=1.0)

    geometry = object.addChild('geometry')
    geometry.addObject('PointCloudContainer', filename='assets/emio-cleaned.ply', name='cloud')

    visual  = object.addChild('visual')
    visual.addObject('PointCloudPoseExtractor', input='@../geometry/cloud', name='extractor')
    visual.addObject('MechanicalObject', template='Rigid3d', name='state', position='@./extractor.poses')
    visual.addObject('RigidMappingSE3', input='@../state', output='@./state', frameIndices=[0])
    visual.addObject("PointCloudVisualModel", name="visual", geometry='@../geometry/cloud', poses='@./state.position')

    simulation = node.addChild('simulation')
    simulation.addObject('EulerImplicitSolver', name='odesolver')   
    simulation.addObject('CGLinearSolver', name='linearSolver', iterations=25, tolerance=1e-9, threshold=1e-9)
    simulation.addChild(object)