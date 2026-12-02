#include <environment/map.hpp>

#include <utils/assert.hpp>

#include <fstream>
#include <sstream>

namespace lamapf {
Map Map::from_file(const std::string &path) {
    std::ifstream input(path);
    VERIFY(input.is_open(), "cannot open map file: " + path);
    Map map;
    input >> map;
    return map;
}

std::istream &operator>>(std::istream &input, Map &map) {
    VERIFY(static_cast<bool>(input), "unable to read map");

    std::string token;
    std::string line;

    std::getline(input, line);
    VERIFY(line.rfind("type", 0) == 0, "unexpected map header: " + line);

    input >> token;
    VERIFY(token == "height", "expected 'height', got: " + token);
    input >> map.rows_;

    input >> token;
    VERIFY(token == "width", "expected 'width', got: " + token);
    input >> map.cols_;

    input >> token;
    VERIFY(token == "map", "expected 'map', got: " + token);

    map.free_.assign(map.cells_num(), 0);
    map.free_num_ = 0;

    for (uint32_t row = 0; row < map.rows_; row++) {
        input >> line;
        VERIFY(line.size() == map.cols_,
               "row " + std::to_string(row) + " has width " +
                       std::to_string(line.size()) + ", expected " +
                       std::to_string(map.cols_));
        for (uint32_t col = 0; col < map.cols_; col++) {
            char c = line[col];
            bool is_free = (c == '.' || c == 'G');
            map.free_[row * map.cols_ + col + 1] = is_free ? 1 : 0;
            map.free_num_ += is_free ? 1 : 0;
        }
    }
    return input;
}
}// namespace lamapf
