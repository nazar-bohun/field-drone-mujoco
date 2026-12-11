"""Viam registry module entry point."""

import asyncio

from viam.module.module import Module

from src.models.simjam_test import SimJamTest  # noqa: F401 (registers the model)


if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
