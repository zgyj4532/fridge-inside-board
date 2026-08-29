#pragma once

// Local secrets are deliberately ignored. The example keeps clean checkouts
// buildable without embedding real credentials.
#if __has_include("dev_secrets.local.h")
#include "dev_secrets.local.h"
#else
#include "dev_secrets.example.h"
#endif
