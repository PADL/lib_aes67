// SPDX-License-Identifier: MIT
// Copyright (c) 2026 PADL Software Pty Ltd. All rights reserved.

/*
 * The compiled part of the C++ library that the core needs. The XMOS tools' own lacks some
 * of it, and the rest brings in run time type information, exceptions, and stdio to say
 * why it aborts: some 13 KB. These are weak, so that another user of that library may
 * have it.
 */

#include <cstdlib>
#include <new>
#include <string>
#include <system_error>

#define WEAK __attribute__((weak))

WEAK void *
operator new(size_t size) {
    void *pointer = malloc(size != 0 ? size : 1);

    if (pointer == nullptr)
        abort();
    return pointer;
}

WEAK void *
operator new(size_t size, const std::nothrow_t &) noexcept {
    return malloc(size != 0 ? size : 1);
}

WEAK void
operator delete(void *pointer) noexcept {
    free(pointer);
}

WEAK void
operator delete(void *pointer, size_t) noexcept {
    free(pointer);
}

namespace std {

WEAK const nothrow_t nothrow{};

[[noreturn]] WEAK void
terminate() noexcept {
    abort();
}

// thrown by the full inplace_vector, which without exceptions then aborts
WEAK bad_alloc::bad_alloc() noexcept {}
WEAK bad_alloc::~bad_alloc() noexcept {}

WEAK const char *
bad_alloc::what() const noexcept {
    return "std::bad_alloc";
}

WEAK exception::~exception() noexcept {}

WEAK const char *
exception::what() const noexcept {
    return "std::exception";
}

inline namespace __1 {

[[noreturn]] WEAK void
__libcpp_verbose_abort(const char *, ...) noexcept {
    abort();
}

WEAK error_category::~error_category() noexcept {}

WEAK error_condition
error_category::default_error_condition(int code) const noexcept {
    return {code, *this};
}

WEAK bool
error_category::equivalent(int code, const error_condition &condition) const noexcept {
    return default_error_condition(code) == condition;
}

WEAK bool
error_category::equivalent(const error_code &code, int condition) const noexcept {
    return *this == code.category() && code.value() == condition;
}

namespace {

struct SystemCategory final : error_category {
    auto name() const noexcept -> const char * override { return "system"; }
    auto message(int) const -> string override { return {}; }
};

constinit SystemCategory category;

} // namespace

WEAK const error_category &
system_category() noexcept {
    return category;
}

// which <string> says are compiled elsewhere, as they are here
template string::basic_string(const string &);
template string::~basic_string();
template string &string::operator=(const string &);
template string &string::assign(const char *, size_t);
template void string::__init(const char *, size_t);
template void string::__grow_by_and_replace(size_t, size_t, size_t, size_t, size_t, size_t, const char *);

} // namespace __1
} // namespace std
