#include "app/dbg/CsvParser.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <algorithm>

namespace robot_control::app::dbg {

bool CsvParser::Load(const std::string& filepath) {
    Clear();

    std::ifstream ifs(filepath);
    if (!ifs.is_open()) {
        std::cerr << "[CsvParser] Failed to open file: " << filepath << std::endl;
        return false;
    }

    std::string line;
    while (std::getline(ifs, line)) {
        // 1. 空行チェック
        if (line.empty()) continue;

        // 2. コメント行チェック (# または // で始まる行)
        // ※行頭の空白を飛ばしてチェック
        size_t first_char = line.find_first_not_of(" \t\r\n");
        if (first_char == std::string::npos) continue; // 空白のみの行

        if (line[first_char] == '#') continue;
        if (line.compare(first_char, 2, "//") == 0) continue;

        // 3. カンマ区切りで分割
        std::vector<std::string> tokens;
        std::stringstream ss(line);
        std::string token;

        while (std::getline(ss, token, ',')) {
            // 前後の空白を除去して格納
            tokens.push_back(trim(token));
        }

        // 行末にカンマがある場合の空トークン処理等は必要に応じて調整
        // ここでは有効なトークンが1つ以上あれば行として登録
        if (!tokens.empty()) {
            rows_.push_back(tokens);
        }
    }

    std::cout << "[CsvParser] Loaded " << rows_.size() << " command lines from " << filepath << std::endl;
    return true;
}

size_t CsvParser::GetRowCount() const {
    return rows_.size();
}

std::vector<std::string> CsvParser::GetRow(size_t index) const {
    if (index >= rows_.size()) {
        return {};
    }
    return rows_[index];
}

void CsvParser::Clear() {
    rows_.clear();
}

std::string CsvParser::trim(const std::string& str) {
    // 前方空白
    size_t first = str.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return ""; // 空白のみ

    // 後方空白
    size_t last = str.find_last_not_of(" \t\r\n");
    
    return str.substr(first, (last - first + 1));
}

} // namespace robot_control::app::dbg