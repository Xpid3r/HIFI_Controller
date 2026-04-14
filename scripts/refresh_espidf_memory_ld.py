Import("env")

from pathlib import Path
import subprocess


def refresh_memory_ld(source, target, env):
    build_dir = Path(env.subst("$BUILD_DIR"))
    config_dir = build_dir / "config"
    sdkconfig_header = config_dir / "sdkconfig.h"
    if not sdkconfig_header.exists():
        print("refresh_espidf_memory_ld: sdkconfig.h not ready, skipping")
        return

    idf_path = Path(env.PioPlatform().get_package_dir("framework-espidf"))
    idf_target = env.BoardConfig().get("build.mcu")
    template = idf_path / "components" / "esp_system" / "ld" / idf_target / "memory.ld.in"
    ld_dir = idf_path / "components" / "esp_system" / "ld"
    compiler = env.subst("$CC")

    command = [
        compiler,
        "-C",
        "-P",
        "-x",
        "c",
        "-E",
        "-I",
        str(config_dir),
        "-I",
        str(ld_dir),
        str(template),
    ]

    result = subprocess.run(command, capture_output=True, text=True, check=True)

    output_paths = [
        build_dir / "memory.ld",
        build_dir / "esp-idf" / "esp_system" / "ld" / "memory.ld",
    ]
    for output_path in output_paths:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(result.stdout, encoding="utf-8")

    print(f"refresh_espidf_memory_ld: refreshed memory.ld for {idf_target}")


env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", refresh_memory_ld)
