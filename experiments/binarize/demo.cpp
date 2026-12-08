#include "binarize.h"

#include <cstdint>
#include <fstream>
#include <iostream>
#include <vector>

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: binarize_demo <input.gray> <output.pgm>\n";
        return 2;
    }

    std::ifstream in(argv[1], std::ios::binary);
    if (!in) {
        std::cerr << "cannot open input: " << argv[1] << "\n";
        return 1;
    }

    std::vector<uint8_t> gray(binarylab::Pixels);
    in.read(reinterpret_cast<char*>(gray.data()), std::streamsize(gray.size()));
    if (!in) {
        std::cerr << "input must be exactly 188x120 bytes\n";
        return 1;
    }

    binarylab::Config cfg;
    binarylab::Result result;
    if (!binarylab::process(gray.data(), binarylab::Width, cfg, result)) {
        std::cerr << "process() rejected the configuration\n";
        return 1;
    }

    std::ofstream out(argv[2], std::ios::binary);
    if (!out) {
        std::cerr << "cannot open output: " << argv[2] << "\n";
        return 1;
    }
    out << "P5\n" << binarylab::Width << ' ' << binarylab::Height << "\n255\n";
    out.write(reinterpret_cast<const char*>(result.binary.data()),
              std::streamsize(result.binary.size()));
    if (!out) {
        std::cerr << "write failed\n";
        return 1;
    }

    const auto& s = result.stats;
    std::cout << "ok: white=" << s.white << " far_otsu=" << s.otsu_far
              << " near_otsu=" << s.otsu << " holes=" << s.filled_holes
              << " removed_blobs=" << s.removed_blobs << "\n";
    return 0;
}
