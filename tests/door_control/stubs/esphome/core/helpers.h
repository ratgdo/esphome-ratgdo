#pragma once
// Stand-in for esphome/core/helpers.h: only what DoorControl and Secplus2Door use.
#include <algorithm>
#include <array>
#include <cstddef>
#include <initializer_list>
#include <iterator>
#include <span>

namespace esphome {
template <typename T>
T clamp(T value, T min, T max) { return std::clamp(value, min, max); }

// clang-format off
// StaticVector, copied verbatim from esphome/core/helpers.h at the 2026.12.0 tag
/// Minimal static vector - saves memory by avoiding std::vector overhead
template<typename T, size_t N> class StaticVector {
 public:
  using value_type = T;
  using iterator = typename std::array<T, N>::iterator;
  using const_iterator = typename std::array<T, N>::const_iterator;
  using reverse_iterator = std::reverse_iterator<iterator>;
  using const_reverse_iterator = std::reverse_iterator<const_iterator>;

 private:
  std::array<T, N> data_;  // intentionally not value-initialized to avoid memset
  size_t count_{0};

 public:
  // User provided, not "= default": otherwise `StaticVector<...> x_{}` members
  // value-initialize and memset data_, defeating the comment above.
  constexpr StaticVector() noexcept {}

  // Iterator range constructor
  template<typename InputIt> StaticVector(InputIt first, InputIt last) {
    while (first != last && count_ < N) {
      data_[count_++] = *first++;
    }
  }

  // Initializer list constructor
  StaticVector(std::initializer_list<T> init) {
    for (const auto &val : init) {
      if (count_ >= N)
        break;
      data_[count_++] = val;
    }
  }

  // Converting constructor from a smaller StaticVector of the same element type
  template<size_t M> StaticVector(const StaticVector<T, M> &other) : StaticVector(other.begin(), other.end()) {
    static_assert(M <= N, "Source StaticVector cannot be larger than the destination");
  }

  // Minimal vector-compatible interface - only what we actually use
  void push_back(const T &value) {
    if (count_ < N) {
      data_[count_++] = value;
    }
  }

  // Clear all elements
  void clear() { count_ = 0; }
  // Set the element count, capped at N. Elements are neither initialized when growing nor destroyed when
  // shrinking; release owning elements before shrinking past them.
  void resize(size_t n) { count_ = n < N ? n : N; }

  // Assign from iterator range
  template<typename InputIt> void assign(InputIt first, InputIt last) {
    count_ = 0;
    while (first != last && count_ < N) {
      data_[count_++] = *first++;
    }
  }

  // Return reference to next element and increment count (with bounds checking)
  T &emplace_next() {
    if (count_ >= N) {
      // Should never happen with proper size calculation
      // Return reference to last element to avoid crash
      return data_[N - 1];
    }
    return data_[count_++];
  }

  size_t size() const { return count_; }
  static constexpr size_t capacity() { return N; }
  bool empty() const { return count_ == 0; }

  // Direct access to underlying data
  T *data() { return data_.data(); }
  const T *data() const { return data_.data(); }

  T &operator[](size_t i) { return data_[i]; }
  const T &operator[](size_t i) const { return data_[i]; }

  // For range-based for loops
  iterator begin() { return data_.begin(); }
  iterator end() { return data_.begin() + count_; }
  const_iterator begin() const { return data_.begin(); }
  const_iterator end() const { return data_.begin() + count_; }

  // Reverse iterators
  reverse_iterator rbegin() { return reverse_iterator(end()); }
  reverse_iterator rend() { return reverse_iterator(begin()); }
  const_reverse_iterator rbegin() const { return const_reverse_iterator(end()); }
  const_reverse_iterator rend() const { return const_reverse_iterator(begin()); }

  // Conversion to std::span for compatibility with span-based APIs
  operator std::span<T>() { return std::span<T>(data_.data(), count_); }
  operator std::span<const T>() const { return std::span<const T>(data_.data(), count_); }
};
// clang-format on
} // namespace esphome
