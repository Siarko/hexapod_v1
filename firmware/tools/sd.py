#!/usr/bin/env python3
"""
Robot SD card over Wi-Fi (firmware src/web/fileApi.*). Connect to the robot's access point first.

  tools/sd.py [-h] ls [remote_dir]          list a directory (default /); -h: sizes in KB / MB
  tools/sd.py tree [remote_dir]             list recursively
  tools/sd.py get <remote> [local]          download a file
  tools/sd.py put <local> [remote]          upload a file (default: /<local file name>)
  tools/sd.py rm <remote>                   remove a file or an empty directory
  tools/sd.py mkdir <remote_dir>
  tools/sd.py pull [remote_dir] [local_dir] download a directory tree (default / -> ./sdcard)
  tools/sd.py push <local_dir> [remote_dir] upload a directory tree (default -> /)

Robot address: --host or $HEXAPOD_HOST, default 192.168.4.1. Python standard library only.
"""
import argparse
import json
import os
import posixpath
import sys
import urllib.error
import urllib.parse
import urllib.request

TIMEOUT = 30


class Robot:
    def __init__(self, host):
        self.base = "http://" + host

    def _request(self, method, endpoint, path, body=None):
        url = "%s%s?path=%s" % (self.base, endpoint, urllib.parse.quote(path, safe="/"))
        request = urllib.request.Request(url, data=body, method=method)
        if body is not None:
            request.add_header("Content-Type", "application/octet-stream")
        try:
            with urllib.request.urlopen(request, timeout=TIMEOUT) as response:
                return response.read()
        except urllib.error.HTTPError as e:
            raise SystemExit("%s %s: %d %s" % (method, path, e.code, e.read().decode(errors="replace")))
        except urllib.error.URLError as e:
            raise SystemExit("cannot reach %s (%s) - connected to the robot's Wi-Fi?" % (self.base, e.reason))

    def ls(self, path):
        return json.loads(self._request("GET", "/api/ls", path))

    def get(self, path):
        return self._request("GET", "/api/file", path)

    def put(self, path, data):
        self._request("PUT", "/api/file", path, data)

    def rm(self, path):
        self._request("DELETE", "/api/file", path)

    def mkdir(self, path):
        self._request("POST", "/api/mkdir", path, b"")


def remote_path(path):
    path = "/" + path.strip("/")
    return posixpath.normpath(path) if path != "/" else "/"


def walk(robot, directory):
    """Yields (remote path, entry) for every entry below directory"""
    for entry in sorted(robot.ls(directory), key=lambda e: (not e["dir"], e["name"])):
        path = posixpath.join(directory, entry["name"])
        yield path, entry
        if entry["dir"]:
            yield from walk(robot, path)


def size(value, human):
    """Bytes, or KB / MB with human"""
    if not human:
        return str(value)
    for unit in ("B", "KB", "MB"):
        if value < 1024:
            return ("%d %s" if unit == "B" else "%.1f %s") % (value, unit)
        value /= 1024
    return "%.1f GB" % value


def main():
    # -h = human readable sizes (like ls -h), the help is --help
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
                                     add_help=False)
    parser.add_argument("--help", action="help", help="show this help")
    parser.add_argument("-h", "--human", action="store_true", help="ls / tree: sizes in KB / MB")
    parser.add_argument("--host", default=os.environ.get("HEXAPOD_HOST", "192.168.4.1"))
    parser.add_argument("command", choices=["ls", "tree", "get", "put", "rm", "mkdir", "pull", "push"])
    parser.add_argument("args", nargs="*")
    args = parser.parse_args()
    robot = Robot(args.host)
    a = args.args

    def arg(i, default=None):
        if i < len(a):
            return a[i]
        if default is None:
            parser.error("%s: missing argument" % args.command)
        return default

    if args.command == "ls":
        for entry in robot.ls(remote_path(arg(0, "/"))):
            print("%10s  %s" % ("<dir>" if entry["dir"] else size(entry["size"], args.human), entry["name"] + ("/" if entry["dir"] else "")))
    elif args.command == "tree":
        for path, entry in walk(robot, remote_path(arg(0, "/"))):
            print("%10s  %s" % ("<dir>" if entry["dir"] else size(entry["size"], args.human), path + ("/" if entry["dir"] else "")))
    elif args.command == "get":
        remote = remote_path(arg(0))
        local = arg(1, posixpath.basename(remote))
        with open(local, "wb") as f:
            f.write(robot.get(remote))
        print("%s -> %s" % (remote, local))
    elif args.command == "put":
        local = arg(0)
        remote = remote_path(arg(1, os.path.basename(local)))
        with open(local, "rb") as f:
            robot.put(remote, f.read())
        print("%s -> %s" % (local, remote))
    elif args.command == "rm":
        robot.rm(remote_path(arg(0)))
    elif args.command == "mkdir":
        robot.mkdir(remote_path(arg(0)))
    elif args.command == "pull":
        remote_root = remote_path(arg(0, "/"))
        local_root = arg(1, "sdcard")
        for path, entry in walk(robot, remote_root):
            local = os.path.join(local_root, posixpath.relpath(path, remote_root))
            if entry["dir"]:
                os.makedirs(local, exist_ok=True)
                continue
            os.makedirs(os.path.dirname(local), exist_ok=True)
            with open(local, "wb") as f:
                f.write(robot.get(path))
            print("%s -> %s" % (path, local))
    elif args.command == "push":
        local_root = arg(0)
        remote_root = remote_path(arg(1, "/"))
        for directory, _, files in os.walk(local_root):
            for name in sorted(files):
                local = os.path.join(directory, name)
                relative = os.path.relpath(local, local_root).replace(os.sep, "/")
                remote = remote_path(posixpath.join(remote_root, relative))
                with open(local, "rb") as f:
                    robot.put(remote, f.read())
                print("%s -> %s" % (local, remote))


if __name__ == "__main__":
    main()
