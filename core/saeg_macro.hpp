#pragma once
#include <array>

#include <string>
#include <vector>
#include <map>
#include <sstream>
#include <cctype>
#include <cstdlib>

#include "saeg_gcode.hpp"

namespace saeg {

namespace macro_detail {

inline void skipsp(const std::string& s, size_t& i) {
    while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) {
        ++i;
    }
}

inline double parse_expr(const std::string& s, size_t& i, double* R);

inline double parse_fact(const std::string& s, size_t& i, double* R) {
    skipsp(s, i);

    if (i < s.size() && s[i] == '(') {
        ++i;
        double v = parse_expr(s, i, R);
        skipsp(s, i);
        if (i < s.size() && s[i] == ')') {
            ++i;
        }
        return v;
    }

    if (i < s.size() && (s[i] == 'R' || s[i] == 'r')) {
        ++i;
        int idx = 0;
        while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {
            idx = idx * 10 + (s[i] - '0');
            ++i;
        }
        return R[idx];
    }

    double v = std::atof(s.c_str() + i);
    while (i < s.size() &&
           (std::isdigit(static_cast<unsigned char>(s[i])) ||
            s[i] == '.' || s[i] == '-' || s[i] == '+')) {
        ++i;
    }
    return v;
}

inline double parse_term(const std::string& s, size_t& i, double* R) {
    double v = parse_fact(s, i, R);

    while (true) {
        skipsp(s, i);
        if (i < s.size() && s[i] == '*') {
            ++i;
            v *= parse_fact(s, i, R);
        } else if (i < s.size() && s[i] == '/') {
            ++i;
            v /= parse_fact(s, i, R);
        } else {
            break;
        }
    }

    return v;
}

inline double parse_expr(const std::string& s, size_t& i, double* R) {
    double v = parse_term(s, i, R);

    while (true) {
        skipsp(s, i);
        if (i < s.size() && s[i] == '+') {
            ++i;
            v += parse_term(s, i, R);
        } else if (i < s.size() && s[i] == '-') {
            ++i;
            v -= parse_term(s, i, R);
        } else {
            break;
        }
    }

    return v;
}

} // namespace macro_detail

inline bool expand_macro(std::istream& in, std::ostream& out) {
    using namespace macro_detail;

    std::vector<std::string> lines;
    std::string s;

    while (std::getline(in, s)) {
        lines.push_back(s);
    }

    std::map<int, int> label_pos;

    for (size_t idx = 0; idx < lines.size(); ++idx) {
        const std::string& line = lines[idx];
        size_t i = 0;
        skipsp(line, i);

        if (i < line.size() && (line[i] == 'N' || line[i] == 'n')) {
            ++i;
            int lab = 0;
            while (i < line.size() && std::isdigit(static_cast<unsigned char>(line[i]))) {
                lab = lab * 10 + (line[i] - '0');
                ++i;
            }
            label_pos[lab] = static_cast<int>(idx);
        }
    }

    double R[100] = {0};

    int pc = 0;
    int guard = 0;

    while (pc < static_cast<int>(lines.size()) && guard++ < 100000) {
        std::string line = lines[pc];
        size_t i = 0;
        skipsp(line, i);

        if (i < line.size() && (line[i] == 'N' || line[i] == 'n')) {
            ++i;
            while (i < line.size() && std::isdigit(static_cast<unsigned char>(line[i]))) {
                ++i;
            }
        }

        skipsp(line, i);

        if (i >= line.size()) {
            ++pc;
            continue;
        }

        char c = static_cast<char>(std::toupper(static_cast<unsigned char>(line[i])));

        if (c == 'R' && line.find('=', i) != std::string::npos) {
            ++i;
            int idx = 0;
            while (i < line.size() && std::isdigit(static_cast<unsigned char>(line[i]))) {
                idx = idx * 10 + (line[i] - '0');
                ++i;
            }
            if (i < line.size() && line[i] == '=') {
                ++i;
                R[idx] = parse_expr(line, i, R);
            }
            ++pc;
            continue;
        }

        if (c == 'I') {
            i += 2;
            double lhs = parse_expr(line, i, R);
            skipsp(line, i);

            std::string op;
            while (i < line.size() && (line[i] == '<' || line[i] == '>' ||
                   line[i] == '=' || line[i] == '!')) {
                op += line[i];
                ++i;
            }

            double rhs = parse_expr(line, i, R);

            int target = -1;
            std::istringstream rest(line.substr(i));
            std::string w;
            while (rest >> w) {
                if (w == "GOTO" || w == "goto") {
                    rest >> target;
                }
            }

            bool cond = false;
            if (op == "<") cond = lhs < rhs;
            else if (op == ">") cond = lhs > rhs;
            else if (op == "<=") cond = lhs <= rhs;
            else if (op == ">=") cond = lhs >= rhs;
            else if (op == "==" || op == "=") cond = lhs == rhs;
            else if (op == "!=" || op == "<>") cond = lhs != rhs;

            if (cond && target >= 0 && label_pos.count(target)) {
                pc = label_pos[target];
            } else {
                ++pc;
            }
            continue;
        }

        if (c == 'G' && std::toupper(static_cast<unsigned char>(line[i + 1])) == 'O') {
            int target = std::atoi(line.c_str() + i + 4);
            if (label_pos.count(target)) {
                pc = label_pos[target];
            } else {
                ++pc;
            }
            continue;
        }

        if (c == 'G') {
            std::istringstream ls(line);
            std::string word;
            std::string out_line;

            while (ls >> word) {
                if ((word[0] == 'X' || word[0] == 'Y' || word[0] == 'Z') &&
                    word.size() > 2 && word[1] == '=' &&
                    (word[2] == 'R' || word[2] == 'r')) {
                    int idx = std::atoi(word.c_str() + 3);
                    std::ostringstream num;
                    num << word[0] << "=" << R[idx];
                    out_line += num.str() + " ";
                } else {
                    out_line += word + " ";
                }
            }

            out << out_line << "\n";
            ++pc;
            continue;
        }

        ++pc;
    }

    return true;
}

} // namespace saeg
