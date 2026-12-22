#ifndef CSV_PARSER_HPP
#define CSV_PARSER_HPP

#include <string>
#include <vector>

namespace robot_control::app::dbg {

/**
 * @brief CSVファイルを読み込み、コマンドと引数のリストとして保持するクラス
 * - コメント行(#, //)や空行はスキップ
 * - カンマ区切りで分割
 * - 各トークンの前後の空白は除去(Trim)
 */
class CsvParser {
public:
    CsvParser() = default;
    ~CsvParser() = default;

    /**
     * @brief CSVファイルを読み込んでパースする
     * @param filepath 絶対パスまたは相対パス
     * @return true: 成功, false: ファイルオープン失敗など
     */
    bool Load(const std::string& filepath);

    /**
     * @brief 読み込んだ行数を返す
     */
    size_t GetRowCount() const;

    /**
     * @brief 指定行のデータを取得する
     * @param index 行番号 (0 ~ GetRowCount()-1)
     * @return トークンのリスト (例: {"MVJ", "0", "10", ...})
     * 範囲外の場合は空のベクタを返す
     */
    std::vector<std::string> GetRow(size_t index) const;

    /**
     * @brief 保持しているデータをクリアする
     */
    void Clear();

private:
    // 解析済みの全データ [行][列]
    std::vector<std::vector<std::string>> rows_;

    // 文字列の前後空白を除去するヘルパー
    std::string trim(const std::string& str);
};

} // namespace robot_control::app::dbg

#endif // CSV_PARSER_HPP