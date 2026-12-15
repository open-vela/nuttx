#!/usr/bin/env python3
############################################################################
# tools/ci/testrun/tests/test_uart_session.py
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more
# contributor license agreements.  See the NOTICE file distributed with
# this work for additional information regarding copyright ownership.  The
# ASF licenses this file to you under the Apache License, Version 2.0 (the
# "License"); you may not use this file except in compliance with the
# License.  You may obtain a copy of the License at
#
#   http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations
# under the License.
#
############################################################################
# encoding: utf-8

import os
import pty
import re
import select
import shutil
import sys
from pathlib import Path

import pexpect
import pytest
import serial

TESTRUN_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TESTRUN_ROOT))

from utils.common import MINICOM_BANNER_RE, connectNuttx, getConfigValue  # noqa: E402


def write_config(path, text):
    path.mkdir(parents=True, exist_ok=True)
    (path / ".config").write_text(text, encoding="utf-8")
    return str(path)


def make_session(tmp_path, method="minicom"):
    vela = write_config(tmp_path / "vela", 'CONFIG_NSH_PROMPT_STRING="nsh> "\n')
    return connectNuttx(
        board="board",
        vela_path=vela,
        dev="/dev/null",
        log_path=str(tmp_path / "logs"),
        fs="/data",
        ota_version=None,
        core="ap",
        sudo=False,
        ci=False,
        method=method,
        target="target",
    )


def test_quoted_prompt_keeps_trailing_space(tmp_path):
    vela = write_config(tmp_path, 'CONFIG_NSH_PROMPT_STRING="nsh> "\n')

    value = getConfigValue(vela, "board", "ap", "NSH_PROMPT_STRING")

    assert value == "nsh> "


def test_unquoted_value_is_not_changed(tmp_path):
    vela = write_config(tmp_path, "CONFIG_UART0_BAUD=921600\n")

    value = getConfigValue(vela, "board", "ap", "UART0_BAUD")

    assert value == "921600"


def test_value_containing_equals_is_preserved(tmp_path):
    vela = write_config(tmp_path, 'CONFIG_NSH_PROMPT_STRING="nsh=> "\n')

    value = getConfigValue(vela, "board", "ap", "NSH_PROMPT_STRING")

    assert value == "nsh=> "


def test_missing_baud_falls_back_to_115200(tmp_path):
    session = make_session(tmp_path)

    assert session.PROMPT == "nsh> "
    assert session.rate == "115200"


@pytest.mark.parametrize(
    "banner",
    [
        "Welcome to minicom 2.8",
        # Localized banner: "Welcome to minicom 2.8" in Chinese.  Keep the
        # source ASCII-only; the repository rejects Chinese in source files.
        "\u6b22\u8fce\u4f7f\u7528 minicom 2.8",
    ],
)
def test_minicom_banner_matches(banner):
    assert re.search(MINICOM_BANNER_RE, banner)


def test_minicom_error_is_not_a_banner():
    assert not re.search(MINICOM_BANNER_RE, "minicom: cannot open /dev/ttyUSB0")


def test_cleanup_without_process_is_safe(tmp_path):
    session = make_session(tmp_path)

    session.cleanup()


def test_serial_cleanup_closes_port_and_log(tmp_path):
    session = make_session(tmp_path, method="serial")
    master, slave = pty.openpty()
    session.ser = serial.Serial(os.ttyname(slave), 115200, timeout=0.1)
    session.logFile = open(tmp_path / "serial.log", "ab+")

    try:
        session.cleanup()

        assert not session.ser.is_open
        assert session.logFile.closed
    finally:
        if session.ser.is_open:
            session.ser.close()
        if not session.logFile.closed:
            session.logFile.close()
        os.close(master)
        os.close(slave)


@pytest.mark.skipif(shutil.which("minicom") is None, reason="minicom not installed")
def test_minicom_cleanup_sends_nothing_to_device(tmp_path):
    session = make_session(tmp_path)
    master, slave = pty.openpty()
    env = dict(os.environ)
    if env.get("TERM", "dumb") == "dumb":
        env["TERM"] = "xterm"

    session.process = pexpect.spawn(
        "minicom",
        [
            "-D",
            os.ttyname(slave),
            "-b",
            "115200",
            "-o",
            "-C",
            str(tmp_path / "minicom.log"),
        ],
        timeout=10,
        env=env,
        dimensions=(40, 120),
    )

    try:
        session.process.expect(MINICOM_BANNER_RE, timeout=10)
        session.cleanup()

        assert not session.process.isalive()
        readable, _, _ = select.select([master], [], [], 0.5)
        assert (os.read(master, 4096) if readable else b"") == b""
    finally:
        if session.process.isalive():
            session.process.close(force=True)
        os.close(master)
        os.close(slave)
