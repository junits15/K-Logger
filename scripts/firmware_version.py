# Puts the git commit into the firmware as its version. The logger shows it before an update is
# installed. Without git, the version is "unknown".
import subprocess

Import("env")


def git_version():
    try:
        return subprocess.run(
            ["git", "describe", "--always", "--dirty", "--abbrev=7", "--exclude=*"],
            cwd=env.subst("$PROJECT_DIR"),
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


version = git_version()
print("Firmware version: " + version)


# Defined for one file only, so that a new commit does not rebuild everything.
def add_version(env, node):
    defines = list(env["CPPDEFINES"]) + [("FIRMWARE_VERSION", env.StringifyMacro(version))]
    return env.Object(node, CPPDEFINES=defines)


env.AddBuildMiddleware(add_version, "*app_info.c")
