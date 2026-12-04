#pragma once

#include <expected>

namespace result {
    // Put the error type first so a project can bind it once and default the value to void.
    template <class Error, class T = void>
    using Result = std::expected<T, Error>;
}
