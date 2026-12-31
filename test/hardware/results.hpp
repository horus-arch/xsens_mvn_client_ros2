/**
 * @file results.hpp
 * @brief Prints the results of a performance test, and saves them: a report to read, and a CSV file
 * with a column for each measure.
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <string>
#include <utility>
#include <vector>

namespace xsens_mvn_client_ros2::test
{

/** @brief What a list of times says, in ms. */
struct Statistics
{
  std::size_t count{0};
  double mean{0.0};
  double deviation{0.0};
  double min{0.0};
  double p05{0.0}; /**< 5 % of them are shorter */
  double p50{0.0}; /**< half of them are shorter */
  double p95{0.0}; /**< 95 % of them are shorter */
  double p99{0.0}; /**< 99 % of them are shorter */
  double max{0.0};
};

/** @brief From where to where a histogram goes, in ms. */
struct Range
{
  double low{0.0};  /**< its start */
  double high{0.0}; /**< its end; as `low`: from the shortest value to p99 */
};

/**
 * @brief Calculates the statistics.
 * @param values The times [ms], sorted.
 * @return The statistics; all 0 without a value.
 */
inline Statistics statisticsOf(const std::vector<double> & values)
{
  if (values.empty()) {
    return {};
  }
  const auto count = static_cast<double>(values.size());
  const auto part = [&values, count](double p) {
    return values[static_cast<std::size_t>(p * (count - 1.0))];
  };
  const double mean = std::accumulate(values.begin(), values.end(), 0.0) / count;
  double squares = 0.0;
  for (const double value : values) {
    squares += (value - mean) * (value - mean);
  }
  return {values.size(),  mean,       std::sqrt(squares / count),
          values.front(), part(0.05), part(0.5),
          part(0.95),     part(0.99), values.back()};
}

/** @brief The results of one run, on the screen and in two files. */
class Results
{
public:
  /**
   * @brief Opens the report. The names of both files have the time in them, so none is overwritten.
   * @param folder Where they go; it is made when it is not there.
   * @param name How they begin.
   */
  Results(const std::filesystem::path & folder, const std::string & name)
  {
    const std::time_t now = std::time(nullptr);
    std::array<char, 32> text{};
    std::strftime(text.data(), text.size(), "_%Y%m%d_%H%M%S", std::localtime(&now));
    path_ = folder / (name + text.data());
    std::filesystem::create_directories(folder);
    report_.open(path_.string() + ".txt");
  }

  /** @brief Writes the CSV file: a column for each measure, with every value. */
  ~Results()
  {
    std::ofstream file(path_.string() + ".csv");
    std::size_t rows = 0;
    for (const auto & [name, values] : columns_) {
      file << name << "_ms,";
      rows = std::max(rows, values.size());
    }
    file << "\n";
    for (std::size_t row = 0; row < rows; ++row) {
      for (const auto & [name, values] : columns_) {
        if (row < values.size()) {
          file << values[row];
        }
        file << ",";
      }
      file << "\n";
    }
    std::printf("\nSaved: %s.txt and .csv\n", path_.string().c_str());
  }

  Results(const Results &) = delete;
  Results & operator=(const Results &) = delete;
  Results(Results &&) = delete;
  Results & operator=(Results &&) = delete;

  /**
   * @brief Writes a line.
   * @param format As for printf.
   * @param ... The values in it.
   */
  [[gnu::format(printf, 2, 3)]] void print(const char * format, ...)
  {
    std::array<char, 512> line{};
    std::va_list values;
    va_start(values, format);
    std::vsnprintf(line.data(), line.size(), format, values);
    va_end(values);
    std::puts(line.data());
    report_ << line.data() << "\n";
  }

  /**
   * @brief Begins a chapter of the report. It gets the next number.
   * @param name What it is, as "MVN JITTER".
   * @param meaning What it measures.
   */
  void begin(const char * name, const char * meaning)
  {
    print("\n[%d] %s  (%s)", ++chapter_, name, meaning);
  }

  /**
   * @brief Writes the statistics and the histogram of one measure, and keeps its values.
   * @param name Its name, also for the column of the CSV file.
   * @param values The times [ms].
   * @param range The range of the histogram.
   * @return The statistics.
   */
  Statistics add(const std::string & name, std::vector<double> values, Range range = {})
  {
    columns_.emplace_back(name, values);
    std::sort(values.begin(), values.end());
    const Statistics all = statisticsOf(values);
    print(
      "  %-20s n=%6zu  mean=%8.3f  std=%7.3f  min=%8.3f  p05=%8.3f  p50=%8.3f  p95=%8.3f  "
      "p99=%8.3f  max=%8.3f  [ms]",
      name.c_str(), all.count, all.mean, all.deviation, all.min, all.p05, all.p50, all.p95, all.p99,
      all.max);
    if (range.high <= range.low) {
      range = {all.min, all.p99};
    }
    printHistogram(values, range);
    return all;
  }

private:
  /**
   * @brief Writes a histogram.
   * @param values The times [ms].
   * @param range Its range; it says how many values are outside.
   */
  void printHistogram(const std::vector<double> & values, const Range & range)
  {
    constexpr std::size_t kBins = 24;
    constexpr std::size_t kWidth = 50;
    const double width = (range.high - range.low) / static_cast<double>(kBins);
    if (width <= 0.0 || values.size() < 4 * kBins) { /* too few say nothing */
      return;
    }
    std::array<std::size_t, kBins> bins{};
    std::size_t outside = 0;
    for (const double value : values) {
      if (value < range.low || value > range.high) {
        ++outside;
      } else {
        ++bins.at(std::min(kBins - 1, static_cast<std::size_t>((value - range.low) / width)));
      }
    }
    print("\n  Histogram: %.3f to %.3f ms, %zu outside", range.low, range.high, outside);
    const std::size_t most = std::max<std::size_t>(1, *std::max_element(bins.begin(), bins.end()));
    for (std::size_t i = 0; i < kBins; ++i) {
      const double start = range.low + width * static_cast<double>(i);
      const std::string bar(bins.at(i) * kWidth / most, '#');
      print("  [%8.3f,%8.3f)  %6zu  |%s", start, start + width, bins.at(i), bar.c_str());
    }
  }

  std::filesystem::path path_; /**< of both files, without .txt and .csv */
  std::ofstream report_;       /**< what is on the screen */
  int chapter_{0};
  std::vector<std::pair<std::string, std::vector<double>>> columns_;
};

}  // namespace xsens_mvn_client_ros2::test
