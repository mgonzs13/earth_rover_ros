#!/usr/bin/env python3
# Copyright (C) 2025 Miguel Ángel González Santamarta
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Publish this computer's microphone to the rover speaker.

Captures raw S16_LE PCM with `arecord` and publishes 10 ms
earth_rover_msgs/msg/AudioChunk messages on `/audio/speaker`.

Requires the robot launch (earth_rover_media_node) to be running and a
subscriber on the target topic. `arecord` must be installed (alsa-utils).

Examples:
  python3 publish_computer_mic.py
  python3 publish_computer_mic.py --device plughw:1,0
  python3 publish_computer_mic.py --topic /earth_rover/audio/speaker
"""

import argparse
import array
import subprocess
import sys

import rclpy
from earth_rover_msgs.msg import AudioChunk
from rclpy.executors import ExternalShutdownException

SUPPORTED_RATES = {8000, 16000, 32000, 44100, 48000}
SUPPORTED_CHANNELS = {1, 2}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--topic",
        default="/audio/speaker",
        help="AudioChunk topic subscribed by earth_rover_media_node "
        "(default: /audio/speaker)",
    )
    parser.add_argument(
        "--device",
        default=None,
        help="ALSA capture device passed to arecord -D (default: arecord "
        "default; list devices with `arecord -l`)",
    )
    parser.add_argument(
        "--sample-rate",
        type=int,
        default=48000,
        help="Capture sample rate in Hz (default: 48000)",
    )
    parser.add_argument(
        "--channels",
        type=int,
        default=1,
        help="Capture channel count, 1 or 2 (default: 1)",
    )
    return parser.parse_args()


def main():
    args = parse_args()

    if args.sample_rate not in SUPPORTED_RATES:
        print(
            f"Unsupported sample rate {args.sample_rate}; choose from "
            f"{sorted(SUPPORTED_RATES)}",
            file=sys.stderr,
        )
        return 2
    if args.channels not in SUPPORTED_CHANNELS:
        print(
            f"Unsupported channel count {args.channels}; choose from "
            f"{sorted(SUPPORTED_CHANNELS)}",
            file=sys.stderr,
        )
        return 2

    arecord_cmd = [
        "arecord",
        "-q",
        "-t",
        "raw",
        "-f",
        "S16_LE",
        "-r",
        str(args.sample_rate),
        "-c",
        str(args.channels),
    ]
    if args.device:
        arecord_cmd.extend(["-D", args.device])

    rclpy.init()
    node = rclpy.create_node("computer_mic_publisher")
    publisher = node.create_publisher(AudioChunk, args.topic, 10)

    samples_per_chunk = args.sample_rate // 100
    bytes_per_chunk = samples_per_chunk * args.channels * 2

    print(
        f"Capturing microphone at {args.sample_rate} Hz, "
        f"{args.channels} channel(s) and publishing on {args.topic}",
        flush=True,
    )
    if args.device:
        print(f"Using ALSA capture device: {args.device}", flush=True)
    print("Press Ctrl+C to stop.", flush=True)

    process = None
    try:
        process = subprocess.Popen(
            arecord_cmd,
            stdout=subprocess.PIPE,
        )

        while rclpy.ok():
            data = process.stdout.read(bytes_per_chunk)
            if not data or len(data) < bytes_per_chunk:
                break
            if not rclpy.ok():
                break

            samples = array.array("h")
            samples.frombytes(data)
            if sys.byteorder != "little":
                samples.byteswap()

            msg = AudioChunk()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.sample_rate = args.sample_rate
            msg.channels = args.channels
            msg.samples = samples.tolist()
            publisher.publish(msg)
            try:
                rclpy.spin_once(node, timeout_sec=0.0)
            except ExternalShutdownException:
                break
    except FileNotFoundError:
        print(
            "Could not find `arecord`. Install alsa-utils or pass a valid " "--device.",
            file=sys.stderr,
        )
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if process is not None:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1.0)
            if process.stdout is not None:
                process.stdout.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == "__main__":
    sys.exit(main())
