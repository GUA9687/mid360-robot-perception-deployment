import json
import socket
import struct
import sys
import time
import xmlrpc.client

import numpy as np


POINTCLOUD2_MD5 = "1158d486dd51d683ce2f1be655c3c181"


def recv_exact(sock, size):
    chunks = []
    remaining = size
    while remaining:
        chunk = sock.recv(remaining)
        if not chunk:
            raise ConnectionError("socket closed before the requested bytes arrived")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def ros_header(fields):
    body = b"".join(
        struct.pack("<I", len(item)) + item
        for item in (f"{key}={value}".encode() for key, value in fields.items())
    )
    return struct.pack("<I", len(body)) + body


def read_u32(data, offset):
    return struct.unpack_from("<I", data, offset)[0], offset + 4


def read_u8(data, offset):
    return data[offset], offset + 1


def read_string(data, offset):
    size, offset = read_u32(data, offset)
    value = data[offset : offset + size].decode(errors="replace")
    return value, offset + size


def pointcloud_metadata(payload):
    offset = 0
    seq, offset = read_u32(payload, offset)
    sec, offset = read_u32(payload, offset)
    nsec, offset = read_u32(payload, offset)
    frame_id, offset = read_string(payload, offset)
    height, offset = read_u32(payload, offset)
    width, offset = read_u32(payload, offset)
    field_count, offset = read_u32(payload, offset)
    fields = []
    for _ in range(field_count):
        name, offset = read_string(payload, offset)
        field_offset, offset = read_u32(payload, offset)
        datatype, offset = read_u8(payload, offset)
        count, offset = read_u32(payload, offset)
        fields.append(
            {
                "name": name,
                "offset": field_offset,
                "datatype": datatype,
                "count": count,
            }
        )
    is_bigendian, offset = read_u8(payload, offset)
    point_step, offset = read_u32(payload, offset)
    row_step, offset = read_u32(payload, offset)
    data_length, offset = read_u32(payload, offset)
    return {
        "seq": seq,
        "stamp": {"sec": sec, "nsec": nsec},
        "frame_id": frame_id,
        "height": height,
        "width": width,
        "fields": fields,
        "is_bigendian": bool(is_bigendian),
        "point_step": point_step,
        "row_step": row_step,
        "data_length": data_length,
        "serialized_length": len(payload),
    }


def decode_pointcloud_points(payload):
    metadata = pointcloud_metadata(payload)
    offset = 0
    _, offset = read_u32(payload, offset)
    _, offset = read_u32(payload, offset)
    _, offset = read_u32(payload, offset)
    _, offset = read_string(payload, offset)
    _, offset = read_u32(payload, offset)
    _, offset = read_u32(payload, offset)
    field_count, offset = read_u32(payload, offset)
    names = []
    formats = []
    offsets = []
    datatype_formats = {2: "u1", 7: "<f4", 8: "<f8"}
    for _ in range(field_count):
        name, offset = read_string(payload, offset)
        field_offset, offset = read_u32(payload, offset)
        datatype, offset = read_u8(payload, offset)
        count, offset = read_u32(payload, offset)
        if datatype not in datatype_formats or count != 1:
            raise ValueError(
                f"unsupported PointField name={name} datatype={datatype} count={count}"
            )
        names.append(name)
        formats.append(datatype_formats[datatype])
        offsets.append(field_offset)
    _, offset = read_u8(payload, offset)
    point_step, offset = read_u32(payload, offset)
    _, offset = read_u32(payload, offset)
    data_length, offset = read_u32(payload, offset)
    dtype = np.dtype(
        {
            "names": names,
            "formats": formats,
            "offsets": offsets,
            "itemsize": point_step,
        }
    )
    points = np.frombuffer(
        payload,
        dtype=dtype,
        count=data_length // point_step,
        offset=offset,
    ).copy()
    return metadata, points


def save_pointcloud_npz(path, metadata, points):
    np.savez_compressed(
        path,
        points=points,
        metadata_json=np.array(json.dumps(metadata, ensure_ascii=False)),
    )


def probe_pointcloud(
    node_uri,
    topic,
    sample_count,
    snapshot_path=None,
    *,
    server_proxy_factory=xmlrpc.client.ServerProxy,
    connect=socket.create_connection,
    clock=time.monotonic,
):
    """Read a bounded PointCloud2 sample from one discovered ROS1 publisher."""
    if isinstance(sample_count, bool) or not isinstance(sample_count, (int, np.integer)):
        raise ValueError("sample_count must be a positive integer")
    sample_count = int(sample_count)
    if sample_count <= 0:
        raise ValueError("sample_count must be a positive integer")
    node_uri = str(node_uri)
    topic = str(topic)
    response = server_proxy_factory(node_uri).requestTopic(
        "/codex_readonly_probe", topic, [["TCPROS"]]
    )
    if response[0] != 1 or response[2][0] != "TCPROS":
        raise RuntimeError(f"requestTopic failed: {response!r}")
    _, host, port = response[2]
    sock = None
    try:
        sock = connect((host, int(port)), timeout=5)
        sock.settimeout(5)
        sock.sendall(
            ros_header(
                {
                    "callerid": "/codex_readonly_probe",
                    "md5sum": POINTCLOUD2_MD5,
                    "topic": topic,
                    "type": "sensor_msgs/PointCloud2",
                    "tcp_nodelay": "1",
                }
            )
        )
        publisher_header_length = struct.unpack("<I", recv_exact(sock, 4))[0]
        recv_exact(sock, publisher_header_length)
        times = []
        point_counts = []
        first_metadata = None
        snapshot_points = None
        for _ in range(sample_count):
            size = struct.unpack("<I", recv_exact(sock, 4))[0]
            payload = recv_exact(sock, size)
            metadata, points = decode_pointcloud_points(payload)
            times.append(clock())
            point_counts.append(len(points))
            if first_metadata is None:
                first_metadata = metadata
                snapshot_points = points
    finally:
        if sock is not None:
            sock.close()
    intervals = [b - a for a, b in zip(times, times[1:])]
    rate = (len(intervals) / sum(intervals)) if intervals and sum(intervals) else None
    if snapshot_path is not None:
        save_pointcloud_npz(snapshot_path, first_metadata, snapshot_points)
    return {
        "topic": topic,
        "transport": {"host": host, "port": int(port)},
        "publisher_header_bytes": publisher_header_length,
        "samples": sample_count,
        "observed_rate_hz": rate,
        "min_interval_s": min(intervals) if intervals else None,
        "max_interval_s": max(intervals) if intervals else None,
        "first_message": first_metadata,
        "snapshot_path": None if snapshot_path is None else str(snapshot_path),
        "snapshot_points": len(snapshot_points),
        "point_counts": point_counts,
    }


def main():
    node_uri = sys.argv[1]
    topic = sys.argv[2]
    sample_count = int(sys.argv[3]) if len(sys.argv) > 3 else 12
    snapshot_path = sys.argv[4] if len(sys.argv) > 4 else None
    report = probe_pointcloud(node_uri, topic, sample_count, snapshot_path)
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
