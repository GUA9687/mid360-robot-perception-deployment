import argparse
import base64
import hashlib
import os
import sys
import threading


def fingerprint_sha256(key_bytes: bytes) -> str:
    digest = hashlib.sha256(key_bytes).digest()
    encoded = base64.b64encode(digest).decode("ascii").rstrip("=")
    return f"SHA256:{encoded}"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--fingerprint-hex")
    parser.add_argument("--verify-key-hex")
    parser.add_argument("--expected")
    parser.add_argument("--host", default="192.168.61.20")
    parser.add_argument("--user", default="comstar")
    parser.add_argument(
        "--expected-fingerprint",
        default="SHA256:UufJ6yWBrjMWcblc9bzGKWRCnVAWHRQYfR3CE1us6d4",
    )
    args = parser.parse_args()
    if args.fingerprint_hex is not None:
        print(fingerprint_sha256(bytes.fromhex(args.fingerprint_hex)))
        return 0
    if args.verify_key_hex is not None:
        actual = fingerprint_sha256(bytes.fromhex(args.verify_key_hex))
        if actual != args.expected:
            print(
                f"host-key-mismatch expected={args.expected} actual={actual}",
                file=sys.stderr,
            )
            return 3
        print("host-key-ok")
        return 0

    import paramiko
    import tkinter as tk
    from tkinter import messagebox, simpledialog

    root = tk.Tk()
    root.withdraw()
    transport = None
    try:
        transport = paramiko.Transport((args.host, 22))
        transport.start_client(timeout=10)
        actual = fingerprint_sha256(transport.get_remote_server_key().asbytes())
        if actual != args.expected_fingerprint:
            messagebox.showerror(
                "SSH 主机身份不匹配",
                f"预期：{args.expected_fingerprint}\n实际：{actual}\n未请求密码。",
                parent=root,
            )
            print(
                f"host-key-mismatch expected={args.expected_fingerprint} actual={actual}",
                file=sys.stderr,
            )
            return 3

        password = simpledialog.askstring(
            "Mid-360 开发主机登录",
            f"请输入 {args.user}@{args.host} 的密码：\n\n"
            "密码只用于本次 SSH 会话，不会写入文件。",
            show="*",
            parent=root,
        )
        if password is None:
            print("login-cancelled", file=sys.stderr)
            return 4
        try:
            transport.auth_password(args.user, password)
        finally:
            password = ""
        if not transport.is_authenticated():
            messagebox.showerror("SSH 登录失败", "认证未成功。", parent=root)
            return 5

        channel = transport.open_session()
        channel.get_pty(term="xterm-256color", width=120, height=40)
        channel.invoke_shell()
        print(
            f"connected user={args.user} host={args.host} fingerprint={actual}",
            flush=True,
        )

        finished = threading.Event()

        def copy_remote_output():
            try:
                while not finished.is_set():
                    data = channel.recv(4096)
                    if not data:
                        break
                    os.write(sys.stdout.fileno(), data)
            finally:
                finished.set()

        reader = threading.Thread(target=copy_remote_output, daemon=True)
        reader.start()
        while not finished.is_set():
            data = sys.stdin.buffer.read(1)
            if not data:
                break
            channel.send(data)
        finished.set()
        channel.close()
        reader.join(timeout=1)
        return 0
    except paramiko.AuthenticationException:
        messagebox.showerror(
            "SSH 登录失败",
            "用户名或密码未通过认证。请不要在聊天中发送密码。",
            parent=root,
        )
        print("authentication-failed", file=sys.stderr)
        return 5
    except Exception as exc:
        messagebox.showerror("SSH 连接失败", str(exc), parent=root)
        print(f"connection-failed: {exc}", file=sys.stderr)
        return 6
    finally:
        if transport is not None:
            transport.close()
        root.destroy()


if __name__ == "__main__":
    raise SystemExit(main())
