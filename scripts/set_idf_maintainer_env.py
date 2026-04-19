import os

Import("env")

# Allow cross-checking nearby ESP-IDF package versions with the currently
# installed Xtensa toolchain for stack A/B experiments. This keeps the main
# firmware logic unchanged while we validate whether the Bluetooth stack itself
# changes the residual crackle behavior.
os.environ["IDF_MAINTAINER"] = "1"

print("set_idf_maintainer_env: enabling IDF_MAINTAINER=1 for ESP-IDF stack A/B experiment")
