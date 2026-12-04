#!/usr/bin/env python3
"""Install the pinned Debian ARM toolchain without administrator privileges.
For Linux x86_64 with dpkg-deb and compatible runtime libraries.
Usage: python3 install_toolchain.py /absolute/install/directory
"""
import hashlib,json,pathlib,subprocess,sys,urllib.request
root=pathlib.Path(sys.argv[1]).resolve()
root.mkdir(parents=True,exist_ok=True)
for package in json.loads(pathlib.Path(__file__).with_name("toolchain-packages.json").read_text()):
    path=root/(package["name"]+".deb")
    if not path.exists():urllib.request.urlretrieve(package["url"],path)
    if hashlib.sha256(path.read_bytes()).hexdigest()!=package["sha256"]:
        raise SystemExit("Checksum mismatch: "+str(path))
    subprocess.run(["dpkg-deb","-x",str(path),str(root/"root")],check=True)
base=root/"root/usr/lib/arm-none-eabi"
for name,target in [("lib","newlib"),("include","../../include/newlib")]:
    link=base/name
    if not link.exists():link.symlink_to(target)
subprocess.run([str(root/"root/usr/bin/arm-none-eabi-gcc"),"--version"],check=True)
print("Set ARM_GCC_BIN="+str(root/"root/usr/bin"))
