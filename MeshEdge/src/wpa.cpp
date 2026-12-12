// Based on Wings 3D 0.8
// Copyright (c) Bjorn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#include "MeshEdge.h"
#include <iostream>
#include <functional>
#include "MeshEdge_util.h"
#include <sstream>
#include <string>
#include <vector>
struct wpa_question {
    std::wstring prompt;
    std::wstring default_value;
    int min_val = 0;
    int max_val = 100;
};
// Parse questions from JSON-like format: [{"prompt":"...","default":"...", "min":0,"max":100},...]
std::vector<wpa_question> parse_questions(const char* qs) {
    std::vector<wpa_question> questions;
    if (!qs || *qs == '\0') return questions;
    std::string json_str(qs);
    size_t pos = 0;
    while ((pos = json_str.find('[')) != std::string::npos) {
        // Find matching closing bracket
        int depth = 1;
        size_t end_pos = pos + 1;
        for (size_t i = pos + 1; i < json_str.length() && depth > 0; ++i) {
            if (json_str[i] == '[') depth++;
            else if (json_str[i] == ']') depth--;
            if (depth == 0) end_pos = i;
        }
        std::string question_str = json_str.substr(pos, end_pos - pos + 1);
        // Extract prompt
        size_t p_start = question_str.find("\"prompt\":\"");
        if (p_start != std::string::npos) {
            p_start += 9;
            size_t p_end = question_str.find('"', p_start);
            if (p_end != std::string::npos) {
                std::wstring prompt = std::wstring(question_str.substr(p_start, p_end - p_start).begin(),
                                                   question_str.substr(p_start, p_end - p_start).end());
                // Extract default value
                size_t d_start = question_str.find("\"default\":\"");
                if (d_start != std::string::npos) {
                    d_start += 11;
                    size_t d_end = question_str.find('"', d_start);
                    if (d_end != std::string::npos) {
                        std::wstring default_val = std::wstring(question_str.substr(d_start, d_end - d_start).begin(),
                                                                question_str.substr(d_start, d_end - d_start).end());
                        // Extract min/max (optional)
                        int min_val = 0, max_val = 100;
                        size_t m_start = question_str.find("\"min\":");
                        if (m_start != std::string::npos) {
                            m_start += 6;
                            size_t m_end = question_str.find(',', m_start);
                            if (m_end == std::string::npos) m_end = question_str.length();
                            try { min_val = std::stoi(question_str.substr(m_start, m_end - m_start)); }
                            catch (...) {}
                        }
                        size_t mx_start = question_str.find("\"max\":");
                        if (mx_start != std::string::npos) {
                            mx_start += 6;
                            size_t mx_end = question_str.find(',', mx_start);
                            if (mx_end == std::string::npos) mx_end = question_str.length();
                            try { max_val = std::stoi(question_str.substr(mx_start, mx_end - mx_start)); }
                            catch (...) {}
                        }
                        questions.push_back({ prompt, default_val, min_val, max_val });
                    }
                }
            }
        }
        json_str.erase(0, end_pos + 1);
    }
    return questions;
}
void wpa_ask(const char* ask, const char* qs, std::function<void()> fun) {
    (void)ask; // Ask flag - not used in this implementation
    auto questions = parse_questions(qs);
    if (questions.empty()) {
        return;
    }
    // Call the callback without arguments (signature is void())
    if (fun) {
        fun();
    }
}