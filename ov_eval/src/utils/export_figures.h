/*
 * Non-interactive figure export for ov_eval.
 *
 * Evaluation tooling only — this header is never included by ov_msckf or
 * ov_core, so it cannot affect estimator behaviour or any A/B comparison.
 *
 * Behaviour:
 *   OV_EVAL_SAVE_DIR unset  -> unchanged interactive matplotlibcpp::show()
 *   OV_EVAL_SAVE_DIR set    -> write <dir>/<prefix><name>.png, close, no show
 *
 * An environment variable is used rather than a positional argument because
 * plot_trajectories is variadic (it loads every argv[i] for i >= 2 as a
 * trajectory file), so a trailing directory argument would be parsed as
 * another trajectory and fail to load.
 *
 * Usage:
 *   OV_EVAL_SAVE_DIR=/path/to/graphs \
 *   OV_EVAL_SAVE_PREFIX=euroc_V1_02_ \
 *   rosrun ov_eval error_singlerun posyaw gt.txt est.txt
 */

#ifndef OV_EVAL_EXPORT_FIGURES_H
#define OV_EVAL_EXPORT_FIGURES_H

#ifdef HAVE_PYTHONLIBS

#include <boost/filesystem.hpp>
#include <cstdlib>
#include <string>

#include "plot/matplotlibcpp.h"
#include "utils/print.h"

namespace ov_eval_export {

/// Output directory for figures; empty string means interactive mode.
inline std::string save_dir() {
  const char *value = std::getenv("OV_EVAL_SAVE_DIR");
  return (value == nullptr) ? std::string() : std::string(value);
}

/// Optional filename prefix, e.g. "euroc_V1_02_", so sequences do not collide.
inline std::string save_prefix() {
  const char *value = std::getenv("OV_EVAL_SAVE_PREFIX");
  return (value == nullptr) ? std::string() : std::string(value);
}

/**
 * @brief Save the current figure if exporting, otherwise show it as before.
 * @param name Stable figure identifier, becomes <prefix><name>.png
 * @param blocking Passed through to matplotlibcpp::show() in interactive mode
 *
 * close() is called after saving so figures do not accumulate across the
 * six plots of error_singlerun or across repeated batch invocations.
 */
inline void show_or_save(const std::string &name, bool blocking) {
  const std::string directory = save_dir();
  if (directory.empty()) {
    matplotlibcpp::show(blocking);
    return;
  }
  boost::filesystem::create_directories(directory);
  const std::string path = (boost::filesystem::path(directory) / (save_prefix() + name + ".png")).string();
  matplotlibcpp::save(path);
  matplotlibcpp::close();
  PRINT_INFO("[EXPORT]: wrote %s\n", path.c_str());
}

} // namespace ov_eval_export

#endif // HAVE_PYTHONLIBS
#endif // OV_EVAL_EXPORT_FIGURES_H
