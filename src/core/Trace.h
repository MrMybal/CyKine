// CyKine — Private implementation-only instrumentation. The host owns the session.
// Copyright (c) 2026 MrMybal CyberAlien — MIT License.
#pragma once

#if defined(CYKINE_TRACE_ENABLED) && CYKINE_TRACE_ENABLED
#include <CyInsightLib/Macros.hpp>
static_assert(CYINSIGHTLIB_ENABLED, "CYKINE_TRACE requires an enabled CyInsightLib runtime");
#define CYKINE_TRACE_SCOPE(name) CYI_SCOPE(name)
#define CYKINE_TRACE_THREAD(name) CYI_THREAD_NAME(name)
#define CYKINE_TRACE_VALUE(id, name, unit, type) CYI_VALUE_DEFINE(id, name, unit, type)
#define CYKINE_TRACE_SET(id, value) CYI_VALUE_SET(id, value)
#define CYKINE_TRACE_LOG(level, message) CYI_LOG(level, "CyKine", message)
#else
#define CYKINE_TRACE_SCOPE(...) ((void)0)
#define CYKINE_TRACE_THREAD(...) ((void)0)
#define CYKINE_TRACE_VALUE(...) static_assert(true, "")
#define CYKINE_TRACE_SET(...) ((void)0)
#define CYKINE_TRACE_LOG(...) ((void)0)
#endif
