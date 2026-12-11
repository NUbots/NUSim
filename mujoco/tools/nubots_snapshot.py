"""./b nubots_snapshot — keep a copy of the current NUbots build under its own target name.

A match runs each team from a NUbots build: the docker volume nubots_<target>_<user>_build and the image
<user>/nubots:<target>. NUbots builds into one volume per target, so to play one version of the stack against another,
build the baseline, snapshot it, then build the candidate:

    (NUbots, on the baseline commit)  ./b build
    (here)                            ./b nubots_snapshot baseline
    (NUbots, on the candidate commit) ./b build
    (here)                            ./b match --game 2 --away-nubots-target baseline

The snapshot is a full copy of the build (its binaries and config), so it keeps running whatever is built next.
"""

import getpass
import re
import subprocess
import sys


def register(command):
    command.description = "Copy the current NUbots build (volume and image) to a new target name for ./b match"
    command.add_argument("name", help="the snapshot's target name, for ./b match --home/--away-nubots-target")
    command.add_argument("--from-target", default="generic", help="the NUbots ./b target to copy (default generic)")
    command.add_argument("--replace", action="store_true", help="overwrite a snapshot of the same name")


def docker(*args, check=True, **kwargs):
    return subprocess.run(["docker", *args], check=check, **kwargs)


def run(name, from_target, replace, **kwargs):
    if not re.fullmatch(r"[a-z0-9][a-z0-9_.-]*", name):
        sys.exit("error: a snapshot name is lower case letters, digits, '.', '_' and '-'")
    if name == from_target:
        sys.exit("error: the snapshot needs a name other than the target it copies")
    user = getpass.getuser()
    source, target = f"nubots_{from_target}_{user}_build", f"nubots_{name}_{user}_build"
    image = f"{user}/nubots:{from_target}"

    if docker("volume", "inspect", source, check=False, capture_output=True).returncode != 0:
        sys.exit(f"error: no NUbots build volume {source}. Build NUbots first (./b target {from_target}, ./b build)")
    if docker("volume", "inspect", target, check=False, capture_output=True).returncode == 0:
        if not replace:
            sys.exit(f"error: {target} exists. Pass --replace to overwrite it")
        docker("volume", "rm", target, capture_output=True)

    print(f"Copying {source} to {target}", flush=True)
    docker("volume", "create", target, capture_output=True)
    # Copied with the build image itself, so no other image has to be pulled
    docker(
        "run", "--rm", "--user", "root", "--entrypoint", "cp",
        "--volume", f"{source}:/from:ro", "--volume", f"{target}:/to",
        image, "-a", "/from/.", "/to/",
    )  # fmt: skip
    # Its own image (one label on top), not just a tag: NUbots' ./b finds its platform from the image the "selected" tag
    # points at, and a second tag on the same image makes it build into the snapshot's volume
    docker(
        "build", "--quiet", "--tag", f"{user}/nubots:{name}", "-",
        input=f"FROM {image}\nLABEL nusim.nubots-snapshot={name}\n", text=True, stdout=subprocess.DEVNULL,
    )  # fmt: skip
    print(f"Snapshot {name}: play it with ./b match --home-nubots-target {name} or --away-nubots-target {name}")
