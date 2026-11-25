/*
 * C2000 TCG helper declarations.
 *
 * Copyright (c) Antmicro, (c) 2026 embeddyn contributors
 * This file is licensed under the MIT License.
 */
#include "def-helper.h"

DEF_HELPER_2(step, i32, env, i32)
DEF_HELPER_2(raise_exception, void, env, i32)

#include "def-helper.h"
