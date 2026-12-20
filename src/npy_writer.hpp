#ifndef AFFINE_MPC_NPY_WRITER_HPP
#define AFFINE_MPC_NPY_WRITER_HPP

#include <filesystem>
#include <string>
#include <vector>

namespace affine_mpc {

/**
 * @brief Internal write-only NPY utility used by MPCLogger fallback output.
 *
 * The raw payloads hold 8-byte little-endian elements, described by `descr`:
 * "<f8" (float64) or "<i8" (int64).
 */
class NpyWriter
{
public:
  static void writeHeader(const std::filesystem::path& header_path,
                          const std::vector<size_t>& shape,
                          const std::string& descr);
  static void writeArrayFromFile(const std::filesystem::path& npy_path,
                                 const std::filesystem::path& raw_path,
                                 const std::vector<size_t>& shape,
                                 const std::string& descr);
};

} // namespace affine_mpc

#endif // AFFINE_MPC_NPY_WRITER_HPP
