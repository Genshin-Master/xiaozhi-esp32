import json
import mimetypes
import os
import sys
import uuid

try:
    import requests
except ImportError:
    print("[ERROR] Missing dependency: requests. Install with: pip install requests", file=sys.stderr)
    sys.exit(1)

from typing import Optional


# ===== User Config (edit here) =====
# 直接在此处填写你的服务器地址、图片路径与其它参数
URL: str = "https://xz.linksai.cn/mcp/vision/explain"
IMAGE: str = r"scripts\\Explan_Api\\猫.jpg"
QUESTION: str = "这张图片是什么？"
TOKEN: Optional[str] = "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9.eyJkYXRhIjoiQWQxYk1NcnpGM1RLNDQ4TTZ3LXc4WWN5dUI5WWRxdDdVMzZtTC1JOUFsbERUMnl2YkduOHRzX3pzelhWcjB1dWpQSW9LLXdXb3lXUkxDRHBCTDFMRXBidDFoM1BEVTU0YkRidFpPN3VaWUszWHZ1aGVIM2dhUT09In0.i74BIvO7pYWl990KvPz1cqYp5uvs2Zc_8cmn86MwmvI"  # e.g., "eyJhbGciOi..."，无则填 None
DEVICE_ID: Optional[str] = "30:ed:a0:e1:86:0d"  # 无则自动生成，如需固定可填 "TEST-ESP32-XXXX"
CLIENT_ID: Optional[str] = "a651366f-8aa2-477e-8b5c-1480ccb7e432"  # 无则自动生成 UUID
TIMEOUT: float = 30.0
INSECURE_TLS: bool = False  # True 表示跳过证书校验（仅测试用）
PRETTY_JSON: bool = True
# ===== End of User Config =====


def infer_mime(path: str) -> str:
    mime, _ = mimetypes.guess_type(path)
    return mime or "application/octet-stream"


def default_device_id() -> str:
    # Best-effort: use host MAC to synthesize a stable test Device-Id
    mac = uuid.getnode()
    mac_hex = ":".join(f"{(mac >> (i * 8)) & 0xFF:02X}" for i in reversed(range(6)))
    return f"TEST-{mac_hex}"


def default_client_id() -> str:
    return str(uuid.uuid4())


def call_explain(url: str,
                 image_path: str,
                 question: str,
                 token: Optional[str],
                 device_id: Optional[str],
                 client_id: Optional[str],
                 timeout: float,
                 verify_tls: bool) -> requests.Response:
    headers = {}
    if device_id:
        headers["Device-Id"] = device_id
    if client_id:
        headers["Client-Id"] = client_id
    if token:
        headers["Authorization"] = f"Bearer {token}"

    filename = os.path.basename(image_path) or "camera.jpg"
    mime = infer_mime(image_path)

    with open(image_path, "rb") as f:
        files = {
            # Match ESP32: name="file"; filename="..."; Content-Type: image/jpeg
            "file": (filename, f, mime),
        }
        data = {
            # Match ESP32: name="question"
            "question": question,
        }

        # requests will build multipart/form-data with boundary automatically.
        # We don't force chunked here; servers that accept ESP32's chunked uploads
        # also accept length-delimited multipart from requests.
        resp = requests.post(
            url,
            headers=headers,
            data=data,
            files=files,
            timeout=timeout,
            verify=verify_tls,
        )
        return resp


def main() -> int:
    if not URL or not IMAGE:
        print("[ERROR] Please set URL and IMAGE in the script config section.", file=sys.stderr)
        return 2

    if not os.path.isfile(IMAGE):
        print(f"[ERROR] Image file not found: {IMAGE}", file=sys.stderr)
        return 2

    device_id = DEVICE_ID or default_device_id()
    client_id = CLIENT_ID or default_client_id()

    print("[INFO] URL        :", URL)
    print("[INFO] Image      :", IMAGE)
    print("[INFO] Question   :", QUESTION)
    print("[INFO] Device-Id  :", device_id)
    print("[INFO] Client-Id  :", client_id)
    print("[INFO] TLS Verify :", not INSECURE_TLS)

    try:
        resp = call_explain(
            url=URL,
            image_path=IMAGE,
            question=QUESTION,
            token=TOKEN,
            device_id=device_id,
            client_id=client_id,
            timeout=TIMEOUT,
            verify_tls=not INSECURE_TLS,
        )
    except requests.RequestException as e:
        print(f"[ERROR] Request failed: {e}", file=sys.stderr)
        return 3

    print("[INFO] Status Code:", resp.status_code)
    body = resp.text

    if PRETTY_JSON:
        try:
            parsed = resp.json()
            print(json.dumps(parsed, ensure_ascii=False, indent=2))
            return 0
        except ValueError:
            pass

    print(body)
    return 0


if __name__ == "__main__":
    sys.exit(main())
