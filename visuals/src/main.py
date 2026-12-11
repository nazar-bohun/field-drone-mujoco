import asyncio
from viam.module.module import Module
from models.scene_visuals import SceneVisuals  # noqa: F401  registers hackathons:h2-drone:scene-visuals

if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
