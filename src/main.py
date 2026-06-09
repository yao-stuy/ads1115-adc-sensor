import asyncio
from viam.module.module import Module
from models.ads1115 import ADS1115  # noqa: F401

if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
