from scene.models import SceneModel

try:
    from scene.compiler import compile_scene
except ImportError:  # trimesh is only needed for 3D scene mesh compilation
    compile_scene = None

__all__ = ["SceneModel", "compile_scene"]

