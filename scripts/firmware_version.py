# Gives the firmware the macro FIRMWARE_VERSION: the version that git has for this project.
import os
import re
import subprocess

from SCons.Errors import UserError

Import("env")
try:
    Import("projenv")
except UserError:  # a run that compiles nothing, like the upload of a finished build, has none
    Return()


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


version = os.environ.get("FIRMWARE_VERSION") or git_version()
if version:
    # The value goes through a command line, and a variable or a git tag may hold anything.
    version = re.sub(r"[^A-Za-z0-9._+/-]", "_", version)
    projenv.Append(CPPDEFINES=[("FIRMWARE_VERSION", env.StringifyMacro(version))])
