#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""通用 GitHub 发版：快照 -> 默认分支 -> tag -> Release -> 附件。

设计要点（都是踩过的坑）：
  · 用「单提交孤儿快照」发布，不带历史；本地分支名要与推送 ref 一致
  · 快照树不能含敏感目录（默认检查 _secrets/）
  · 历史 Release 一律保留，只新建/更新当前版本
  · 正文优先读 docs/release-notes/<tag>.md，其次用 git log 生成

用法：
    python tools/publish_github.py --dry-run
    python tools/publish_github.py                       # 用 github 远端推导 owner/repo
    python tools/publish_github.py --repo me/fw --branch main
    python tools/publish_github.py --no-release --no-asset
    python tools/publish_github.py --notes-file CHANGELOG.md

环境变量：GH_TOKEN（优先）/ 读取 <repo>/_secrets/github_token.txt
"""
import argparse
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# GitHub API/上传域名默认直连；如本地 DNS 被污染可用 --api-ip/--upload-ip 指定
API_HOST = "api.github.com"
UPLOAD_HOST = "uploads.github.com"
API_IP_DEFAULT = "140.82.113.6"
UPLOAD_IP_DEFAULT = "20.205.243.161"

SENSITIVE_DIRS = ("_secrets/",)

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass


def sh(cmd, check=True, quiet=False):
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
    if not quiet:
        for ln in ((r.stdout or "") + (r.stderr or "")).strip().splitlines()[-3:]:
            print("   " + ln)
    if check and r.returncode != 0:
        sys.exit("命令失败: %s" % (cmd if isinstance(cmd, str) else " ".join(cmd)))
    return r


def git_out(*args):
    return subprocess.run(["git"] + list(args), cwd=ROOT, capture_output=True,
                          text=True, encoding="utf-8", errors="replace").stdout.strip()


def detect_repo(remote):
    url = git_out("remote", "get-url", remote)
    m = re.search(r"[:/]([^/:]+)/([^/]+?)(?:\.git)?$", url)
    return "%s/%s" % (m.group(1), m.group(2)) if m else ""


def read_version(version_header):
    p = os.path.join(ROOT, version_header)
    txt = io.open(p, encoding="utf-8").read()
    v = {k: int(re.search(r"SG_VER_%s\s+(\d+)" % k, txt).group(1))
         for k in ("MAJOR", "YEAR", "WEEK", "BUILD")}
    return "%02d.%d.%d.%d" % (v["MAJOR"], v["YEAR"], v["WEEK"], v["BUILD"])


def token():
    env = os.environ.get("GH_TOKEN", "").strip()
    if env:
        return env
    p = os.path.join(ROOT, "_secrets", "github_token.txt")
    if os.path.exists(p):
        return io.open(p, encoding="utf-8").read().strip()
    sys.exit("缺少令牌：设置 GH_TOKEN，或放 _secrets/github_token.txt")


def curl(method, url, tok, json_file=None, data_file=None, headers=None, resolve=None):
    cmd = ["curl.exe", "-s", "-w", "\n%{http_code}"]
    if resolve:
        cmd += ["--resolve", "%s:443:%s" % resolve]
    cmd += ["-X", method, "-H", "Authorization: Bearer " + tok,
            "-H", "Accept: application/vnd.github+json"]
    if json_file:
        cmd += ["-H", "Content-Type: application/json", "--data-binary", "@" + json_file]
    if data_file:
        cmd += ["-H", "Content-Type: application/octet-stream", "--data-binary", "@" + data_file]
    for h in (headers or []):
        cmd += ["-H", h]
    cmd.append(url)
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
    body, _, code = r.stdout.rpartition("\n")
    return code.strip(), body


def make_snapshot(tag, dry_run):
    print("[1/4] 生成公开快照")
    if dry_run:
        print("   (dry-run 跳过)")
        return None
    sh(["git", "checkout", "-q", "--orphan", "tmp-publish"], quiet=True)
    sh(["git", "rm", "-r", "--cached", ".", "-q"], quiet=True)
    sh(["git", "add", "-A"], quiet=True)
    files = git_out("ls-files").splitlines()
    bad = [f for f in files if f.startswith(SENSITIVE_DIRS)]
    if bad:
        sh(["git", "checkout", "-q", git_out("rev-parse", "--abbrev-ref", "HEAD")], quiet=True)
        sys.exit("快照里混进了敏感文件: %s" % bad[:3])
    sh(["git", "commit", "-q", "-m", "snapshot: %s" % tag], quiet=True)
    sha = git_out("rev-parse", "HEAD")
    print("   快照 %s（%d 个文件）" % (sha[:8], len(files)))
    return sha


def push(sha, tag, remote, branch, dry_run):
    print("[2/4] 推 %s 与 tag" % branch)
    if dry_run:
        print("   git branch -f %s <sha>; push %s %s; tag %s" % (branch, remote, branch, tag))
        return
    sh(["git", "branch", "-f", branch, sha], quiet=True)
    sh(["git", "push", "-f", remote, "%s:%s" % (branch, branch)])
    sh(["git", "tag", "-f", "-a", tag, "-m", "release %s（公开快照）" % tag, sha], quiet=True)
    sh(["git", "push", "-f", remote, tag])


def restore():
    base = subprocess.run(["git", "rev-parse", "--abbrev-ref", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    if base == "tmp-publish":
        sh(["git", "checkout", "-q", "master"], quiet=True)
    sh(["git", "branch", "-D", "tmp-publish"], quiet=True)


def changelog(since):
    out = git_out("log", "--oneline", "--no-merges", "%s..HEAD" % since)
    lines = [ln.strip() for ln in out.splitlines() if ln.strip()]
    return "\n".join("- " + ln for ln in lines[:40]) or "- 常规更新"


def make_zip(tag):
    path = os.path.join(tempfile.gettempdir(), "firmwares-%s.zip" % tag)
    if os.path.exists(path):
        os.remove(path)
    shutil.make_archive(path[:-4], "zip", os.path.join(ROOT, "firmwares"))
    return path


def write_json(obj, name):
    p = os.path.join(tempfile.gettempdir(), name)
    with io.open(p, "w", encoding="utf-8", newline="") as f:
        json.dump(obj, f, ensure_ascii=False)
    return p


def release(repo, tag, title, body, asset, tok, api_ip, up_ip, dry_run):
    print("[3/4] 发布 Release")
    base = "https://%s/repos/%s" % (API_HOST, repo)
    resolve = (API_HOST, api_ip) if api_ip else None
    code, resp = curl("GET", base + "/releases/tags/" + tag, tok, resolve=resolve)
    rid = None
    try:
        rid = json.loads(resp).get("id")
    except Exception:
        rid = None

    jf = write_json({"name": "%s —— %s" % (tag, title), "body": body}, "gh_rel.json")
    if rid:
        print("   已存在 Release id=%s，更新文案" % rid)
        if not dry_run:
            c, _ = curl("PATCH", base + "/releases/%s" % rid, tok, json_file=jf, resolve=resolve)
            print("   PATCH ->", c)
    else:
        print("   新建 Release")
        if dry_run:
            return
        c, resp = curl("POST", base + "/releases", tok, json_file=jf, resolve=resolve)
        print("   POST ->", c)
        rid = json.loads(resp).get("id") if c.startswith("2") else None

    if not rid or not asset:
        print("[4/4] 跳过附件")
        return
    print("[4/4] 上传附件")
    name = os.path.basename(asset)
    up_resolve = (UPLOAD_HOST, up_ip) if up_ip else None
    c, r0 = curl("GET", base + "/releases/%s/assets" % rid, tok, resolve=resolve)
    try:
        existing = [a.get("name") for a in json.loads(r0)]
    except Exception:
        existing = []
    if name in existing:
        print("   附件已存在，跳过:", name)
        return
    c, _ = curl("POST",
                "https://%s/repos/%s/releases/%s/assets?name=%s" % (UPLOAD_HOST, repo, rid, name),
                tok, data_file=asset, headers=["Content-Type: application/zip"], resolve=up_resolve)
    print("   upload ->", c, name, "%.1f MB" % (os.path.getsize(asset) / 1048576))


def main():
    ap = argparse.ArgumentParser(description="GitHub 发版（快照 + 分支 + tag + Release）")
    ap.add_argument("--repo", default="", help="owner/name，默认从远端 URL 推导")
    ap.add_argument("--remote", default="github", help="git 远端名，默认 github")
    ap.add_argument("--branch", default="main", help="发布分支名，默认 main")
    ap.add_argument("--version-header", default="include/version_sg.h")
    ap.add_argument("--title", default="固件更新")
    ap.add_argument("--notes-file", default="")
    ap.add_argument("--since", default="", help="changelog 起始 tag，默认上一个 tag")
    ap.add_argument("--api-ip", default=API_IP_DEFAULT, help="api.github.com 的 IP（DNS 污染时指定）")
    ap.add_argument("--upload-ip", default=UPLOAD_IP_DEFAULT)
    ap.add_argument("--no-release", action="store_true")
    ap.add_argument("--no-asset", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    repo = a.repo or detect_repo(a.remote)
    if not repo:
        sys.exit("无法确定仓库：请用 --repo owner/name")
    tag = read_version(a.version_header)
    prev = a.since or git_out("describe", "--tags", "--abbrev=0", "HEAD^") or "HEAD~10"

    notes_path = os.path.join("docs", "release-notes", tag + ".md")
    if a.notes_file:
        body = io.open(os.path.join(ROOT, a.notes_file), encoding="utf-8").read()
    elif os.path.exists(os.path.join(ROOT, notes_path)):
        body = io.open(os.path.join(ROOT, notes_path), encoding="utf-8").read()
        print("   使用版本说明:", notes_path)
    else:
        body = "## 变更\n\n%s\n" % changelog(prev)

    print("版本 %s   仓库 %s   远端 %s   分支 %s" % (tag, repo, a.remote, a.branch))
    sha = make_snapshot(tag, a.dry_run)
    push(sha, tag, a.remote, a.branch, a.dry_run)
    if sha:
        restore()
    if a.no_release:
        print("跳过 Release（--no-release）")
        return 0
    asset = None if a.no_asset else make_zip(tag)
    release(repo, tag, a.title, body, asset, token(), a.api_ip, a.upload_ip, a.dry_run)
    print("完成")
    return 0


if __name__ == "__main__":
    sys.exit(main())
