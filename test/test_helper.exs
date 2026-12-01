# SPDX-FileCopyrightText: 2026 James Harton
#
# SPDX-License-Identifier: Apache-2.0

Application.ensure_all_started(:mimic)

# The first output needs a control-loop tick after both messages land, which
# can take well over assert_receive's default 100 ms bound on a loaded CI runner.
ExUnit.start(assert_receive_timeout: 5_000)
