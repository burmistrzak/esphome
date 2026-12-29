import esphome.codegen as cg
from esphome.types import ConfigType
from tests.testing_helpers import ComponentManifestOverride


def override_manifest(manifest: ComponentManifestOverride) -> None:
    # The listener is compiled only when `ota:` is configured, which the unit tests have no config for.
    async def to_code_testing(config: ConfigType) -> None:
        cg.add_define("USE_OTA_STATE_LISTENER")
        cg.add_define("ESPHOME_OTA_GLOBAL_LISTENER_COUNT", 1)

    manifest.to_code = to_code_testing
    # get_global_ota_callback() and the listener list live in ota_backend.cpp
    manifest.dependencies = manifest.dependencies + ["ota"]
