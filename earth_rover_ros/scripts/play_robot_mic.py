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

"""Play the rover microphone audio on this computer's speakers.

Subscribes to the robot's `earth_rover_msgs/msg/AudioChunk` stream and
plays the signed 16-bit PCM through `aplay` in real time.

Requires the robot launch (earth_rover_media_node) to be running and
`aplay` (alsa-utils). Use `--device` to choose an ALSA playback device
(`aplay -l`); by default the ALSA default output is used.

Examples:
  python3 play_robot_mic.py
  python3 play_robot_mic.py --device plughw:1,0
  python3 play_robot_mic.py --topic /earth_rover/audio/mic
"""

import argparse
import array
import queue
import subprocess
import sys

import rclpy
from earth_rover_msgs.msg import AudioChunk
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile

SUPPORTED_RATES = {8000, 16000, 32000, 44100, 48000}
SUPPORTED_CHANNELS = {1, 2}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--topic",
        default="/audio/mic",
        help="AudioChunk topic published by earth_rover_media_node "
        "(default: /audio/mic)",
    )
    parser.add_argument(
        "--device",
        default=None,
        help="ALSA playback device passed to aplay -D (default: ALSA "
        "default; list devices with `aplay -l`)",
    )
    return parser.parse_args()


def samples_to_little_endian_bytes(samples):
    values = array.array("h", samples)
    if sys.byteorder != "little":
        values.byteswap()
    return values.tobytes()


def start_player(rate, channels, device):
    command = [
        "aplay",
        "-q",
        "-t",
        "raw",
        "-f",
        "S16_LE",
        "-r",
        str(rate),
        "-c",
        str(channels),
    ]
    if device:
        command.extend(["-D", device])
    print(
        f"Playing rover microphone audio at {rate} Hz, {channels} channel(s)"
        + (f" on ALSA device {device}" if device else ""),
        flush=True,
    )
    return subprocess.Popen(
        command,
        stdin=subprocess.PIPE,
        stdout=subprocess.DEVNULL,
    )


def stop_player(process):
    if process is None:
        return
    if process.poll() is None:
        try:
            process.stdin.close()
        except (BrokenPipeError, OSError):
            pass
        try:
            process.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1.0)
    elif process.stdin is not None:
        try:
            process.stdin.close()
        except (BrokenPipeError, OSError):
            pass


def main():
    args = parse_args()

    rclpy.init()
    node = rclpy.create_node("robot_mic_player")
    audio_queue = queue.Queue(maxsize=100)

    def audio_callback(msg):
        if (
            msg.sample_rate not in SUPPORTED_RATES
            or msg.channels not in SUPPORTED_CHANNELS
            or not msg.samples
            or len(msg.samples) % msg.channels != 0
        ):
            node.get_logger().warn(
                f"Ignoring invalid AudioChunk (rate={msg.sample_rate}, "
                f"channels={msg.channels}, samples={len(msg.samples)})",
                throttle_duration_sec=5.0,
            )
            return
        try:
            audio_queue.put_nowait(
                (
                    msg.sample_rate,
                    msg.channels,
                    samples_to_little_endian_bytes(msg.samples),
                )
            )
        except queue.Full:
            node.get_logger().warn(
                "Audio playback queue full; dropping rover audio chunk",
                throttle_duration_sec=5.0,
            )

    subscription = node.create_subscription(
        AudioChunk, args.topic, audio_callback, QoSProfile(depth=10)
    )

    print(f"Listening for rover microphone audio on {args.topic}", flush=True)
    print("Press Ctrl+C to stop.", flush=True)

    player = None
    stream_format = None
    try:
        while rclpy.ok():
            try:
                rclpy.spin_once(node, timeout_sec=0.01)
            except ExternalShutdownException:
                break

            while True:
                try:
                    rate, channels, data = audio_queue.get_nowait()
                except queue.Empty:
                    break

                if stream_format != (rate, channels):
                    stop_player(player)
                    player = None
                    try:
                        player = start_player(rate, channels, args.device)
                    except FileNotFoundError:
                        print(
                            "Could not find `aplay`. Install alsa-utils.",
                            file=sys.stderr,
                        )
                        return 1
                    stream_format = (rate, channels)

                if player is None or player.poll() is not None:
                    print(
                        "aplay exited unexpectedly; stopping playback",
                        file=sys.stderr,
                    )
                    return 1
                try:
                    player.stdin.write(data)
                    player.stdin.flush()
                except (BrokenPipeError, OSError):
                    print(
                        "aplay stopped unexpectedly; stopping playback",
                        file=sys.stderr,
                    )
                    return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop_player(player)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == "__main__":
    sys.exit(main())
