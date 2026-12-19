#ifndef AFFINE_MPC_NPZ_WRITER_HPP
#define AFFINE_MPC_NPZ_WRITER_HPP

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace affine_mpc {

/**
 * @brief Internal write-only NPZ utility used by MPCLogger.
 */
class NpzWriter
{
public:
  enum class CompressionMode
  {
    Stored,
    Deflated,
  };

  explicit NpzWriter(
      const std::filesystem::path& path,
      CompressionMode compression_mode = CompressionMode::Deflated);
  ~NpzWriter() noexcept;

  NpzWriter(const NpzWriter&) = delete;
  NpzWriter& operator=(const NpzWriter&) = delete;
  NpzWriter(NpzWriter&&) noexcept = default;
  NpzWriter& operator=(NpzWriter&&) noexcept = default;

  void addArray(const std::string& name,
                const float* data,
                const std::vector<size_t>& shape);
  void addArray(const std::string& name,
                const double* data,
                const std::vector<size_t>& shape);
  void addArray(const std::string& name,
                const std::int32_t* data,
                const std::vector<size_t>& shape);
  void addArray(const std::string& name,
                const std::int64_t* data,
                const std::vector<size_t>& shape);
  /// Adds a raw file of 8-byte little-endian elements described by `descr`,
  /// "<f8" (float64) or "<i8" (int64).
  void addArrayFromFile(const std::string& name,
                        const std::filesystem::path& raw_path,
                        const std::vector<size_t>& shape,
                        const std::string& descr);

  void addScalar(const std::string& name, float value);
  void addScalar(const std::string& name, double value);
  void addScalar(const std::string& name, std::int32_t value);
  void addScalar(const std::string& name, std::int64_t value);
  /// Adds a 0-d NumPy string array ('<U'); invalid UTF-8 becomes U+FFFD.
  void addString(const std::string& name, const std::string& value);

  void finalize();

private:
  struct Impl;
  void ensureNotFinalized() const;
  template <typename T>
  void addArrayImpl(const std::string& name,
                    const T* data,
                    const std::vector<size_t>& shape);
  void addNpyBytes(const std::string& name,
                   const std::vector<std::uint8_t>& npy_bytes);
  std::unique_ptr<Impl> impl_;
};

} // namespace affine_mpc

#endif // AFFINE_MPC_NPZ_WRITER_HPP
