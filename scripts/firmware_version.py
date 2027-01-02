# Gives the firmware the macro FIRMWARE_VERSION: the version that git has for this project.
import subprocess

Import("env", "projenv")


def git_version():
    # --git-dir=.git keeps git from taking a repository in a folder above the project.
    try:
        described = subprocess.run(
            ["git", "--git-dir=.git", "describe", "--tags", "--always", "--dirty"],
            cwd=env.subst("$PROJECT_DIR"),
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            encoding="utf-8",
            errors="replace",
        )
    except OSError:  # there is no git
        return ""
    return described.stdout.strip() if described.returncode == 0 else ""


version = git_version()
if version:
    projenv.Append(CPPDEFINES=[("FIRMWARE_VERSION", env.StringifyMacro(version))])
