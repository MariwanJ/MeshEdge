// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_ff_wings.h"

#include "MeshEdge_face_cmd.h"
#include "MeshEdge_material.h"
#include "MeshEdge_shape.h"
#include "MeshEdge_we.h"






namespace MeshEdge_ff_wings {


    class deflate_bits_t {
    public:
        explicit deflate_bits_t(const std::vector<std::uint8_t>& bytes) : bytes_(bytes) {}

        std::uint32_t read_bits(unsigned count) {
            std::uint32_t result = 0;
            for (unsigned bit = 0; bit < count; ++bit) {
                if (offset_ >= bytes_.size()) {
                    throw std::invalid_argument("truncated compressed Wings file");
                }
                result |= static_cast<std::uint32_t>(
                    (bytes_[offset_] >> bit_offset_) & 1u) << bit;
                if (++bit_offset_ == 8) {
                    bit_offset_ = 0;
                    ++offset_;
                }
            }
            return result;
        }

        void align_to_byte() {
            if (bit_offset_ != 0) {
                bit_offset_ = 0;
                ++offset_;
            }
        }

        std::uint8_t read_byte() {
            align_to_byte();
            if (offset_ >= bytes_.size()) {
                throw std::invalid_argument("truncated compressed Wings file");
            }
            return bytes_[offset_++];
        }

        std::uint16_t read_le_u16() {
            const std::uint16_t low = read_byte();
            return static_cast<std::uint16_t>(low |
                                              (static_cast<std::uint16_t>(read_byte()) << 8));
        }

    private:
        const std::vector<std::uint8_t>& bytes_;
        std::size_t offset_ = 0;
        unsigned bit_offset_ = 0;
    };

    class huffman_t {
    public:
        void build(const std::vector<unsigned>& lengths) {
            std::array<unsigned, 16> counts{};
            for (unsigned length : lengths) {
                if (length > 15) throw std::invalid_argument("invalid DEFLATE code length");
                if (length != 0) ++counts[length];
            }

            unsigned code = 0;
            std::array<unsigned, 16> next_code{};
            for (unsigned bits = 1; bits <= 15; ++bits) {
                code = (code + counts[bits - 1]) << 1;
                next_code[bits] = code;
            }

            lookup_.assign(16, {});
            maximum_length_ = 0;
            for (std::size_t symbol = 0; symbol < lengths.size(); ++symbol) {
                const unsigned length = lengths[symbol];
                if (length == 0) continue;
                const unsigned canonical = next_code[length]++;
                lookup_[length].emplace(canonical, static_cast<int>(symbol));
                maximum_length_ = std::max(maximum_length_, length);
            }
            if (maximum_length_ == 0) {
                throw std::invalid_argument("empty DEFLATE Huffman tree");
            }
        }

        int decode(deflate_bits_t& bits) const {
            unsigned code = 0;
            for (unsigned length = 1; length <= maximum_length_; ++length) {
                code = (code << 1) | bits.read_bits(1);
                const auto symbol = lookup_[length].find(code);
                if (symbol != lookup_[length].end()) return symbol->second;
            }
            throw std::invalid_argument("invalid DEFLATE Huffman code");
        }

    private:
        std::vector<std::map<unsigned, int>> lookup_;
        unsigned maximum_length_ = 0;
    };


       std::uint32_t read_be_u32(const std::vector<std::uint8_t>& data, std::size_t& offset) {
        if (offset + 4 > data.size()) throw std::invalid_argument("truncated Wings file");
        const std::uint32_t value =
            (static_cast<std::uint32_t>(data[offset]) << 24) |
            (static_cast<std::uint32_t>(data[offset + 1]) << 16) |
            (static_cast<std::uint32_t>(data[offset + 2]) << 8) |
            static_cast<std::uint32_t>(data[offset + 3]);
        offset += 4;
        return value;
    }



    std::vector<std::uint8_t> inflate_zlib(const std::vector<std::uint8_t>& input,
                                           std::size_t expected_size) {
        if (input.size() < 6 || expected_size > maximum_term_size) {
            throw std::invalid_argument("invalid compressed Wings file size");
        }
        const unsigned cmf = input[0];
        const unsigned flg = input[1];
        if ((cmf & 0x0f) != 8 || (cmf >> 4) > 7 ||
            ((cmf << 8) | flg) % 31 != 0 || (flg & 0x20) != 0) {
            throw std::invalid_argument("unsupported zlib stream in Wings file");
        }

        std::vector<std::uint8_t> deflate_data(
            input.begin() + 2, input.end() - 4);
        deflate_bits_t bits(deflate_data);
        std::vector<std::uint8_t> output;
        output.reserve(expected_size);

        constexpr std::array<unsigned, 29> length_base{
            3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27,
            31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258
        };
        constexpr std::array<unsigned, 29> length_extra{
            0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
            3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0
        };
        constexpr std::array<unsigned, 30> distance_base{
            1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129,
            193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097,
            6145, 8193, 12289, 16385, 24577
        };
        constexpr std::array<unsigned, 30> distance_extra{
            0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6,
            6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13
        };

        bool final_block = false;
        while (!final_block) {
            final_block = bits.read_bits(1) != 0;
            const unsigned block_type = bits.read_bits(2);
            if (block_type == 0) {
                bits.align_to_byte();
                const std::uint16_t length = bits.read_le_u16();
                const std::uint16_t complement = bits.read_le_u16();
                if (static_cast<std::uint16_t>(~length) != complement ||
                    output.size() + length > expected_size) {
                    throw std::invalid_argument("invalid uncompressed DEFLATE block");
                }
                for (unsigned i = 0; i < length; ++i) output.push_back(bits.read_byte());
                continue;
            }
            if (block_type == 3) {
                throw std::invalid_argument("reserved DEFLATE block type");
            }

            huffman_t literal_codes;
            huffman_t distance_codes;
            if (block_type == 1) {
                std::vector<unsigned> literal_lengths(288);
                for (unsigned i = 0; i <= 143; ++i) literal_lengths[i] = 8;
                for (unsigned i = 144; i <= 255; ++i) literal_lengths[i] = 9;
                for (unsigned i = 256; i <= 279; ++i) literal_lengths[i] = 7;
                for (unsigned i = 280; i <= 287; ++i) literal_lengths[i] = 8;
                literal_codes.build(literal_lengths);
                distance_codes.build(std::vector<unsigned>(32, 5));
            }
            else {
                const unsigned literal_count = bits.read_bits(5) + 257;
                const unsigned distance_count = bits.read_bits(5) + 1;
                const unsigned code_count = bits.read_bits(4) + 4;
                constexpr std::array<unsigned, 19> order{
                    16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15
                };
                std::vector<unsigned> code_lengths(19, 0);
                for (unsigned i = 0; i < code_count; ++i) {
                    code_lengths[order[i]] = bits.read_bits(3);
                }
                huffman_t code_codes;
                code_codes.build(code_lengths);

                std::vector<unsigned> combined_lengths;
                combined_lengths.reserve(literal_count + distance_count);
                while (combined_lengths.size() < literal_count + distance_count) {
                    const int symbol = code_codes.decode(bits);
                    if (symbol <= 15) {
                        combined_lengths.push_back(static_cast<unsigned>(symbol));
                    }
                    else if (symbol == 16) {
                        if (combined_lengths.empty()) {
                            throw std::invalid_argument("invalid DEFLATE repeat code");
                        }
                        const unsigned repeat = bits.read_bits(2) + 3;
                        if (combined_lengths.size() + repeat > literal_count + distance_count) {
                            throw std::invalid_argument("DEFLATE code lengths exceed their table");
                        }
                        combined_lengths.insert(combined_lengths.end(), repeat,
                                                combined_lengths.back());
                    }
                    else if (symbol == 17 || symbol == 18) {
                        const unsigned repeat = symbol == 17
                            ? bits.read_bits(3) + 3
                            : bits.read_bits(7) + 11;
                        if (combined_lengths.size() + repeat > literal_count + distance_count) {
                            throw std::invalid_argument("DEFLATE code lengths exceed their table");
                        }
                        combined_lengths.insert(combined_lengths.end(), repeat, 0);
                    }
                    else {
                        throw std::invalid_argument("invalid DEFLATE code-length symbol");
                    }
                }
                std::vector<unsigned> literal_lengths(
                    combined_lengths.begin(), combined_lengths.begin() + literal_count);
                std::vector<unsigned> distance_lengths(
                    combined_lengths.begin() + literal_count, combined_lengths.end());
                literal_codes.build(literal_lengths);
                distance_codes.build(distance_lengths);
            }

            for (;;) {
                const int symbol = literal_codes.decode(bits);
                if (symbol < 256) {
                    if (output.size() >= expected_size) {
                        throw std::invalid_argument("DEFLATE output exceeds declared size");
                    }
                    output.push_back(static_cast<std::uint8_t>(symbol));
                    continue;
                }
                if (symbol == 256) break;
                if (symbol < 257 || symbol > 285) {
                    throw std::invalid_argument("invalid DEFLATE length symbol");
                }

                const std::size_t length_index = static_cast<std::size_t>(symbol - 257);
                const std::size_t length = length_base[length_index] +
                    bits.read_bits(length_extra[length_index]);
                const int distance_symbol = distance_codes.decode(bits);
                if (distance_symbol < 0 || distance_symbol >= 30) {
                    throw std::invalid_argument("invalid DEFLATE distance symbol");
                }
                const std::size_t distance = distance_base[distance_symbol] +
                    bits.read_bits(distance_extra[distance_symbol]);
                if (distance == 0 || distance > output.size() ||
                    output.size() + length > expected_size) {
                    throw std::invalid_argument("invalid DEFLATE back-reference");
                }
                for (std::size_t i = 0; i < length; ++i) {
                    output.push_back(output[output.size() - distance]);
                }
            }
        }

        if (output.size() != expected_size) {
            throw std::invalid_argument("Wings file has an invalid decompressed size");
        }
        const std::size_t checksum_offset = input.size() - 4;
        const std::uint32_t expected_adler =
            (static_cast<std::uint32_t>(input[checksum_offset]) << 24) |
            (static_cast<std::uint32_t>(input[checksum_offset + 1]) << 16) |
            (static_cast<std::uint32_t>(input[checksum_offset + 2]) << 8) |
            static_cast<std::uint32_t>(input[checksum_offset + 3]);
        std::uint32_t a = 1;
        std::uint32_t b = 0;
        for (std::uint8_t byte : output) {
            a = (a + byte) % 65521;
            b = (b + a) % 65521;
        }
        if (((b << 16) | a) != expected_adler) {
            throw std::invalid_argument("Wings file has an invalid zlib checksum");
        }
        return output;
    }

    class term_reader_t {
    public:
        explicit term_reader_t(const std::vector<std::uint8_t>& data) : data_(data) {}

        term_t read_versioned_term() {
            if (read_u8() != 131) throw std::invalid_argument("invalid Erlang term version");
            return read_term(0);
        }

        term_t read_term(unsigned depth) {
            if (depth > 256) throw std::invalid_argument("Erlang term nesting is too deep");
            const std::uint8_t tag = read_u8();
            switch (tag) {
            case 97:
                return integer_term(read_u8());
            case 98: {
                const std::uint32_t value = read_u32();
                return integer_term(static_cast<std::int32_t>(value));
            }
            case 70: {
                const std::uint64_t bits = read_u64();
                double value;
                std::memcpy(&value, &bits, sizeof(value));
                return real_term(value);
            }
            case 99: {
                const std::string text = read_text(31);
                char* end = nullptr;
                const double value = std::strtod(text.c_str(), &end);
                if (end == text.c_str()) throw std::invalid_argument("invalid Erlang float");
                return real_term(value);
            }
            case 100:
                return atom_term(read_text(read_u16()));
            case 115:
                return atom_term(read_text(read_u8()));
            case 118:
                return atom_term(read_text(read_u16()));
            case 119:
                return atom_term(read_text(read_u8()));
            case 104:
                return read_container(term_kind_t::tuple, read_u8(), depth);
            case 105:
                return read_container(term_kind_t::tuple, read_u32(), depth);
            case 106:
                return term_t{};
            case 107: {
                term_t value;
                value.kind = term_kind_t::string;
                value.text = read_text(read_u16());
                return value;
            }
            case 108: {
                term_t value = read_container(term_kind_t::list, read_u32(), depth);
                const term_t tail = read_term(depth + 1);
                if (tail.kind != term_kind_t::nil) {
                    throw std::invalid_argument("improper Erlang lists are unsupported");
                }
                return value;
            }
            case 109: {
                const std::uint32_t length = read_u32();
                if (length > maximum_term_size || offset_ + length > data_.size()) {
                    throw std::invalid_argument("invalid Erlang binary length");
                }
                term_t value;
                value.kind = term_kind_t::binary;
                value.bytes.assign(data_.begin() + offset_, data_.begin() + offset_ + length);
                offset_ += length;
                return value;
            }
            case 110:
                return read_big_integer(read_u8());
            case 111:
                return read_big_integer(read_u32());
            default:
                throw std::invalid_argument("unsupported Erlang external term tag: " +
                                            std::to_string(tag));
            }
        }

        bool at_end() const { return offset_ == data_.size(); }

    private:
        std::uint8_t read_u8() {
            if (offset_ >= data_.size()) throw std::invalid_argument("truncated Erlang term");
            return data_[offset_++];
        }

        std::uint16_t read_u16() {
            const std::uint16_t high = read_u8();
            return static_cast<std::uint16_t>((high << 8) | read_u8());
        }

        std::uint32_t read_u32() {
            return read_be_u32(data_, offset_);
        }

        std::uint64_t read_u64() {
            std::uint64_t value = 0;
            for (unsigned i = 0; i < 8; ++i) value = (value << 8) | read_u8();
            return value;
        }

        std::string read_text(std::size_t length) {
            if (length > maximum_term_size || offset_ + length > data_.size()) {
                throw std::invalid_argument("invalid Erlang string length");
            }
            std::string text(data_.begin() + offset_, data_.begin() + offset_ + length);
            offset_ += length;
            return text;
        }

        term_t read_container(term_kind_t kind, std::size_t count, unsigned depth) {
            if (count > maximum_term_size / sizeof(term_t)) {
                throw std::invalid_argument("Erlang collection is too large");
            }
            term_t value;
            value.kind = kind;
            value.elements.reserve(count);
            for (std::size_t i = 0; i < count; ++i) {
                value.elements.push_back(read_term(depth + 1));
            }
            return value;
        }

        term_t read_big_integer(std::size_t length) {
            const std::uint8_t sign = read_u8();
            if (length > 8) throw std::invalid_argument("Erlang integer exceeds 64 bits");
            std::uint64_t value = 0;
            for (std::size_t i = 0; i < length; ++i) {
                value |= static_cast<std::uint64_t>(read_u8()) << (8 * i);
            }
            if (sign != 0) {
                if (value > static_cast<std::uint64_t>(
                    std::numeric_limits<std::int64_t>::max()) + 1) {
                    throw std::invalid_argument("negative Erlang integer exceeds 64 bits");
                }
                if (value == static_cast<std::uint64_t>(
                    std::numeric_limits<std::int64_t>::max()) + 1) {
                    return integer_term(std::numeric_limits<std::int64_t>::min());
                }
                return integer_term(-static_cast<std::int64_t>(value));
            }
            if (value > static_cast<std::uint64_t>(
                std::numeric_limits<std::int64_t>::max())) {
                throw std::invalid_argument("Erlang integer exceeds 64 bits");
            }
            return integer_term(static_cast<std::int64_t>(value));
        }

        const std::vector<std::uint8_t>& data_;
        std::size_t offset_ = 0;
    };

    term_t atom_term(std::string value) {
        term_t term;
        term.kind = term_kind_t::atom;
        term.text = std::move(value);
        return term;
    }

    term_t integer_term(std::int64_t value) {
        term_t term;
        term.kind = term_kind_t::integer;
        term.integer = value;
        return term;
    }

    term_t real_term(double value) {
        term_t term;
        term.kind = term_kind_t::real;
        term.real = value;
        return term;
    }

    term_t binary_term(std::vector<std::uint8_t> value) {
        term_t term;
        term.kind = term_kind_t::binary;
        term.bytes = std::move(value);
        return term;
    }

    term_t tuple_term(std::vector<term_t> value) {
        term_t term;
        term.kind = term_kind_t::tuple;
        term.elements = std::move(value);
        return term;
    }

    term_t list_term(std::vector<term_t> value) {
        if (value.empty()) return term_t{};
        term_t term;
        term.kind = term_kind_t::list;
        term.elements = std::move(value);
        return term;
    }

    const term_t& tuple_element(const term_t& term, std::size_t index,
                                std::size_t expected_size) {
        if (term.kind != term_kind_t::tuple ||
            term.elements.size() != expected_size ||
            index >= expected_size) {
            throw std::invalid_argument("invalid Erlang tuple in Wings file");
        }
        return term.elements[index];
    }

    const std::vector<term_t>& list_elements(const term_t& term) {
        if (term.kind == term_kind_t::nil) {
            static const std::vector<term_t> empty;
            return empty;
        }
        if (term.kind != term_kind_t::list) {
            throw std::invalid_argument("expected an Erlang list in Wings file");
        }
        return term.elements;
    }

    std::string term_string(const term_t& term) {
        if (term.kind == term_kind_t::atom || term.kind == term_kind_t::string) {
            return term.text;
        }
        if (term.kind == term_kind_t::list) {
            std::string value;
            value.reserve(term.elements.size());
            for (const term_t& character : term.elements) {
                if (character.kind != term_kind_t::integer ||
                    character.integer < 0 || character.integer > 255) {
                    throw std::invalid_argument("invalid Erlang string in Wings file");
                }
                value.push_back(static_cast<char>(character.integer));
            }
            return value;
        }
        throw std::invalid_argument("expected an Erlang atom or string in Wings file");
    }

    std::string term_atom(const term_t& term) {
        if (term.kind != term_kind_t::atom) {
            throw std::invalid_argument("expected an Erlang atom in Wings file");
        }
        return term.text;
    }

    double term_number(const term_t& term) {
        if (term.kind == term_kind_t::real) return term.real;
        if (term.kind == term_kind_t::integer) return static_cast<double>(term.integer);
        throw std::invalid_argument("expected an Erlang number in Wings file");
    }

    int term_integer(const term_t& term) {
        if (term.kind != term_kind_t::integer ||
            term.integer < std::numeric_limits<int>::min() ||
            term.integer > std::numeric_limits<int>::max()) {
            throw std::invalid_argument("expected an in-range Erlang integer in Wings file");
        }
        return static_cast<int>(term.integer);
    }

    const term_t* find_property(const term_t& properties, const std::string& name) {
        for (const term_t& property : list_elements(properties)) {
            if (property.kind == term_kind_t::tuple && property.elements.size() == 2 &&
                property.elements[0].kind == term_kind_t::atom &&
                property.elements[0].text == name) {
                return &property.elements[1];
            }
        }
        return nullptr;
    }

    glm::vec3 term_vec3(const term_t& term) {
        if (term.kind != term_kind_t::tuple || term.elements.size() != 3) {
            throw std::invalid_argument("expected an Erlang RGB tuple in Wings file");
        }
        return {
            static_cast<float>(term_number(term.elements[0])),
            static_cast<float>(term_number(term.elements[1])),
            static_cast<float>(term_number(term.elements[2]))
        };
    }

    material_value_t term_material_value(const term_t& term) {
        if (term.kind == term_kind_t::real || term.kind == term_kind_t::integer) {
            return static_cast<float>(term_number(term));
        }
        if (term.kind == term_kind_t::atom) {
            if (term.text == "true") return true;
            if (term.text == "false") return false;
            return term.text;
        }
        if (term.kind == term_kind_t::tuple && term.elements.size() == 3) {
            return term_vec3(term);
        }
        if (term.kind == term_kind_t::string || term.kind == term_kind_t::list) {
            return term_string(term);
        }
        throw std::invalid_argument("unsupported Wings material attribute value");
    }

    void apply_material_property(material_t& material, const std::string& name,
                                 const term_t& value) {
        if (name == "ambient") material.ambient = term_vec3(value);
        else if (name == "diffuse") material.diffuse = term_vec3(value);
        else if (name == "specular") material.specular = term_vec3(value);
        else if (name == "shininess") material.shininess =
            static_cast<float>(term_number(value));
        else if (name == "opacity") material.opacity =
            static_cast<float>(term_number(value));
        else if (name == "twosided") {
            if (value.kind != term_kind_t::atom ||
                (value.text != "true" && value.text != "false")) {
                throw std::invalid_argument("invalid Wings material twosided value");
            }
            material.twosided = value.text == "true";
        }
        else if (name == "diffuse_map" && value.kind == term_kind_t::tuple &&
                 value.elements.size() == 3) {
            const int width = term_integer(value.elements[0]);
            const int height = term_integer(value.elements[1]);
            const term_t& bytes = value.elements[2];
            if (width <= 0 || height <= 0 || bytes.kind != term_kind_t::binary ||
                static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(height) * 3 !=
                bytes.bytes.size()) {
                throw std::invalid_argument("invalid Wings texture data");
            }
            material_texture_t texture;
            texture.width = width;
            texture.height = height;
            texture.rgb = bytes.bytes;
            material.texture = std::move(texture);
        }
        else if (name == "diffuse_map") {
            material.diffuse_map =
                value.kind == term_kind_t::atom && value.text == "none"
                ? std::string{}
            : term_string(value);
        }
        else {
            material.attr.push_back({ name, term_material_value(value) });
        }
    }

    st_t import_materials(const term_t& term, const st_t& initial_state) {
        st_t state = initial_state;
        for (const term_t& item : list_elements(term)) {
            if (item.kind != term_kind_t::tuple || item.elements.size() != 2) {
                throw std::invalid_argument("invalid material entry in Wings file");
            }
            const std::string name = term_string(item.elements[0]);
            material_t material{};
            material.name = name;
            for (const term_t& property : list_elements(item.elements[1])) {
                if (property.kind != term_kind_t::tuple ||
                    property.elements.size() != 2) {
                    throw std::invalid_argument("invalid material property in Wings file");
                }
                apply_material_property(material, term_atom(property.elements[0]),
                                        property.elements[1]);
            }
            const auto existing = state.mat.find(name);
            material.id = existing == state.mat.end()
                ? next_material_id(state.mat)
                : existing->second.id;
            state.mat[name] = std::move(material);
        }
        return state;
    }

    std::string face_material_name(const term_t& material) {
        if (material.kind == term_kind_t::atom || material.kind == term_kind_t::string) {
            return term_string(material);
        }
        const auto& names = list_elements(material);
        return names.empty() ? "default" : term_string(names.front());
    }

    std::vector<glm::vec3> read_vertices(const term_t& term) {
        std::vector<glm::vec3> vertices;
        if (term.kind == term_kind_t::list || term.kind == term_kind_t::nil) {
            vertices.reserve(list_elements(term).size());
            for (const term_t& value : list_elements(term)) {
                vertices.push_back(term_vec3(value));
            }
            return vertices;
        }
        if (term.kind != term_kind_t::binary || term.bytes.size() % 24 != 0) {
            throw std::invalid_argument("invalid vertex data in Wings file");
        }
        vertices.reserve(term.bytes.size() / 24);
        for (std::size_t offset = 0; offset < term.bytes.size(); offset += 24) {
            glm::vec3 vertex;
            float* coordinates[] = { &vertex.x, &vertex.y, &vertex.z };
            for (unsigned axis = 0; axis < 3; ++axis) {
                std::uint64_t bits = 0;
                for (unsigned byte = 0; byte < 8; ++byte) {
                    bits = (bits << 8) | term.bytes[offset + axis * 8 + byte];
                }
                double value;
                std::memcpy(&value, &bits, sizeof(value));
                if (!std::isfinite(value)) {
                    throw std::invalid_argument("non-finite vertex in Wings file");
                }
                *coordinates[axis] = static_cast<float>(value);
            }
            vertices.push_back(vertex);
        }
        return vertices;
    }

    std::vector<int> read_integer_list(const term_t& term) {
        std::vector<int> result;
        for (const term_t& item : list_elements(term)) result.push_back(term_integer(item));
        return result;
    }

    int material_id_for_name(const std::string& name, st_t& state) {
        auto material = state.mat.find(name);
        if (material != state.mat.end()) return material->second.id;
        material_t placeholder{};
        placeholder.id = next_material_id(state.mat);
        placeholder.name = name;
        state.mat.emplace(name, placeholder);
        return placeholder.id;
    }

    std::vector<edge_name_t> read_hard_edges(const term_t& term,
                                             std::size_t vertex_count) {
        std::vector<edge_name_t> edges;
        for (const term_t& pair : list_elements(term)) {
            if (pair.kind != term_kind_t::tuple || pair.elements.size() != 2) {
                throw std::invalid_argument("invalid hard edge in Wings file");
            }
            int first = term_integer(pair.elements[0]);
            int second = term_integer(pair.elements[1]);
            if (first < 0 || second < 0 ||
                static_cast<std::size_t>(first) >= vertex_count ||
                static_cast<std::size_t>(second) >= vertex_count || first == second) {
                throw std::invalid_argument("hard edge vertex is outside the mesh");
            }
            if (first > second) std::swap(first, second);
            edges.emplace_back(first, second);
        }
        return edges;
    }

    bool has_selected_property(const term_t& properties, const term_t*& selected) {
        selected = find_property(properties, "selected");
        return selected != nullptr;
    }

    void import_object_selection(const term_t& properties, const std::string& mode,
                                 int shape_id, const we_t& mesh, st_t& state) {
        const term_t* selected = nullptr;
        if (!has_selected_property(properties, selected)) return;
        if (mode == "body") {
            state.sel.emplace_back(shape_id, std::set<int>{ 0 });
            return;
        }

        std::set<int> selection;
        if (mode == "vertex") {
            for (int index : read_integer_list(*selected)) {
                if (mesh.vs.count(index) == 0) {
                    throw std::invalid_argument("selected vertex is outside the mesh");
                }
                selection.insert(index);
            }
        }
        else if (mode == "face") {
            for (int index : read_integer_list(*selected)) {
                if (mesh.fs.count(index) == 0) {
                    throw std::invalid_argument("selected face is outside the mesh");
                }
                selection.insert(index);
            }
        }
        else if (mode == "edge") {
            for (const term_t& pair : list_elements(*selected)) {
                if (pair.kind != term_kind_t::tuple || pair.elements.size() != 2) {
                    throw std::invalid_argument("invalid selected edge in Wings file");
                }
                int first = term_integer(pair.elements[0]);
                int second = term_integer(pair.elements[1]);
                bool found = false;
                for (const auto& [edge_id, edge] : mesh.es) {
                    if ((edge.vs == first && edge.ve == second) ||
                        (edge.vs == second && edge.ve == first)) {
                        selection.insert(edge_id);
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    throw std::invalid_argument("selected edge is not present in the mesh");
                }
            }
        }
        if (!selection.empty()) state.sel.emplace_back(shape_id, std::move(selection));
    }

    st_t import_v1(const term_t& root, const st_t& current_state,
                   const std::filesystem::path& path, bool replace_scene) {
        const term_t& shapes_term = tuple_element(root, 2, 5);
        const term_t& materials_term = tuple_element(root, 3, 5);
        const term_t& properties_term = tuple_element(root, 4, 5);

        st_t state = current_state;
        if (replace_scene) {
            state.shapes.clear();
            state.hidden.clear();
            state.faces.clear();
            state.ssel.clear();
            state.hsel.clear();
            state.onext = 100;
        }
        state.sel.clear();
        state = import_materials(materials_term, state);
        const term_t* selection_mode = find_property(properties_term, "selmode");
        if (selection_mode) {
            const std::string mode = term_atom(*selection_mode);
            if (mode != "body" && mode != "face" && mode != "edge" && mode != "vertex") {
                throw std::invalid_argument("unknown selection mode in Wings file");
            }
            state.selmode = mode;
        }

        for (const term_t& shape_term : list_elements(shapes_term)) {
            if (shape_term.kind != term_kind_t::tuple || shape_term.elements.size() != 4 ||
                term_atom(shape_term.elements[0]) != "object") {
                throw std::invalid_argument("invalid object entry in Wings file");
            }
            const std::string name = term_string(shape_term.elements[1]);
            const term_t& geometry = shape_term.elements[2];
            if (geometry.kind != term_kind_t::tuple || geometry.elements.size() != 4 ||
                term_atom(geometry.elements[0]) != "winged") {
                throw std::invalid_argument("invalid winged-edge mesh in Wings file");
            }

            faces_t faces;
            for (const term_t& face_term : list_elements(geometry.elements[1])) {
                if (face_term.kind != term_kind_t::tuple || face_term.elements.size() != 2) {
                    throw std::invalid_argument("invalid face entry in Wings file");
                }
                const std::string material_name = face_material_name(face_term.elements[0]);
                const int material_id = material_id_for_name(material_name, state);
                const std::vector<int> vertices = read_integer_list(face_term.elements[1]);
                if (vertices.size() < 3) {
                    throw std::invalid_argument("Wings file contains a face with fewer than three vertices");
                }
                faces.emplace_back(material_id, vertices);
            }
            std::vector<glm::vec3> vertices = read_vertices(geometry.elements[2]);
            std::vector<edge_name_t> hard_edges =
                read_hard_edges(geometry.elements[3], vertices.size());
            if (faces.empty() || vertices.empty()) {
                throw std::invalid_argument("Wings file contains an empty mesh");
            }

            const we_t mesh = MeshEdge_we::build(faces, vertices, hard_edges);
            state = MeshEdge_shape::new_shape(name, mesh, state);
            const int shape_id = state.onext - 1;
            import_object_selection(shape_term.elements[3], state.selmode,
                                    shape_id, mesh, state);
        }
        state.file = replace_scene ? path.string() : current_state.file;
        state.saved = replace_scene;
        state.drag = "undefined";
        return state;
    }

    std::vector<glm::vec3> transform_v0_vertices(const term_t& matrix_term,
                                                 std::vector<glm::vec3> vertices) {
        std::vector<double> matrix;
        if (matrix_term.kind == term_kind_t::tuple ||
            matrix_term.kind == term_kind_t::list) {
            for (const term_t& value : matrix_term.elements) {
                matrix.push_back(term_number(value));
            }
        }
        else if (matrix_term.kind != term_kind_t::atom) {
            throw std::invalid_argument("invalid transform in old Wings file");
        }

        std::array<double, 12> values{
            1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0
        };
        if (matrix.size() == 12) {
            std::copy(matrix.begin(), matrix.end(), values.begin());
        }
        else if (matrix.size() == 16) {
            const std::array<std::size_t, 12> indices{
                0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14
            };
            for (std::size_t i = 0; i < indices.size(); ++i) {
                values[i] = matrix[indices[i]];
            }
        }
        else if (!matrix.empty()) {
            throw std::invalid_argument("unsupported transform size in old Wings file");
        }

        for (glm::vec3& vertex : vertices) {
            const double x = vertex.x;
            const double y = vertex.y;
            const double z = vertex.z;
            const double transformed_x =
                0.1 * (x * values[0] + y * values[3] + z * values[6]) + values[9];
            const double transformed_y =
                0.1 * (x * values[1] + y * values[4] + z * values[7]) + values[10];
            const double transformed_z =
                0.1 * (x * values[2] + y * values[5] + z * values[8]) + values[11];
            if (!std::isfinite(transformed_x) || !std::isfinite(transformed_y) ||
                !std::isfinite(transformed_z)) {
                throw std::invalid_argument("old Wings transform produced an invalid vertex");
            }
            vertex = glm::vec3(static_cast<float>(transformed_x),
                               static_cast<float>(transformed_y),
                               static_cast<float>(transformed_z));
        }
        return vertices;
    }

    st_t import_v0(const term_t& root, const st_t& current_state,
                   const std::filesystem::path& path, bool replace_scene) {
        st_t state = current_state;
        if (replace_scene) {
            state.shapes.clear();
            state.hidden.clear();
            state.faces.clear();
            state.ssel.clear();
            state.hsel.clear();
            state.onext = 100;
        }
        state.sel.clear();

        for (const term_t& shape_term : list_elements(tuple_element(root, 2, 3))) {
            if (shape_term.kind != term_kind_t::tuple || shape_term.elements.size() != 5 ||
                term_atom(shape_term.elements[0]) != "object") {
                throw std::invalid_argument("invalid old Wings object entry");
            }
            const std::string name = term_string(shape_term.elements[1]);
            const term_t& geometry = shape_term.elements[3];
            if (geometry.kind != term_kind_t::tuple || geometry.elements.size() != 3 ||
                term_atom(geometry.elements[0]) != "winged") {
                throw std::invalid_argument("invalid old Wings mesh");
            }

            faces_t faces;
            for (const term_t& face_term : list_elements(geometry.elements[1])) {
                if (face_term.kind != term_kind_t::tuple || face_term.elements.size() != 2) {
                    throw std::invalid_argument("invalid face in old Wings file");
                }
                const int material_id =
                    material_id_for_name(face_material_name(face_term.elements[0]), state);
                const std::vector<int> face_vertices =
                    read_integer_list(face_term.elements[1]);
                if (face_vertices.size() < 3) {
                    throw std::invalid_argument("old Wings face has fewer than three vertices");
                }
                faces.emplace_back(material_id, face_vertices);
            }
            std::vector<glm::vec3> vertices =
                read_vertices(geometry.elements[2]);
            vertices = transform_v0_vertices(shape_term.elements[2], std::move(vertices));
            const term_t* hard_edges_term =
                find_property(shape_term.elements[4], "hard_edges");
            const std::vector<edge_name_t> hard_edges = hard_edges_term
                ? read_hard_edges(*hard_edges_term, vertices.size())
                : std::vector<edge_name_t>{};
            if (faces.empty() || vertices.empty()) {
                throw std::invalid_argument("old Wings file contains an empty mesh");
            }

            const we_t mesh = MeshEdge_we::build(faces, vertices, hard_edges);
            state = MeshEdge_shape::new_shape(name, mesh, state);
        }
        state.file = replace_scene ? path.string() : current_state.file;
        state.saved = replace_scene;
        state.drag = "undefined";
        return state;
    }

    void append_u8(std::vector<std::uint8_t>& output, std::uint8_t value) {
        output.push_back(value);
    }

    void append_be_u16(std::vector<std::uint8_t>& output, std::uint16_t value) {
        append_u8(output, static_cast<std::uint8_t>(value >> 8));
        append_u8(output, static_cast<std::uint8_t>(value));
    }

    void append_be_u32(std::vector<std::uint8_t>& output, std::uint32_t value) {
        append_u8(output, static_cast<std::uint8_t>(value >> 24));
        append_u8(output, static_cast<std::uint8_t>(value >> 16));
        append_u8(output, static_cast<std::uint8_t>(value >> 8));
        append_u8(output, static_cast<std::uint8_t>(value));
    }

    void append_be_u64(std::vector<std::uint8_t>& output, std::uint64_t value) {
        for (int shift = 56; shift >= 0; shift -= 8) {
            append_u8(output, static_cast<std::uint8_t>(value >> shift));
        }
    }

    void write_term(const term_t& term, std::vector<std::uint8_t>& output) {
        switch (term.kind) {
        case term_kind_t::atom: {
            if (term.text.size() > std::numeric_limits<std::uint16_t>::max()) {
                throw std::invalid_argument("Wings atom is too long");
            }
            const bool latin1 = std::all_of(term.text.begin(), term.text.end(),
                                            [](unsigned char ch) { return ch < 0x80; });
            append_u8(output, latin1 ? 100 : 118);
            append_be_u16(output, static_cast<std::uint16_t>(term.text.size()));
            output.insert(output.end(), term.text.begin(), term.text.end());
            break;
        }
        case term_kind_t::integer:
            if (term.integer >= 0 && term.integer <= 255) {
                append_u8(output, 97);
                append_u8(output, static_cast<std::uint8_t>(term.integer));
            }
            else if (term.integer >= std::numeric_limits<std::int32_t>::min() &&
                     term.integer <= std::numeric_limits<std::int32_t>::max()) {
                append_u8(output, 98);
                append_be_u32(output, static_cast<std::uint32_t>(
                    static_cast<std::int32_t>(term.integer)));
            }
            else {
                throw std::invalid_argument("Wings integer exceeds native file range");
            }
            break;
        case term_kind_t::real:
            append_u8(output, 70);
            append_be_u64(output, std::bit_cast<std::uint64_t>(term.real));
            break;
        case term_kind_t::binary:
            append_u8(output, 109);
            if (term.bytes.size() > std::numeric_limits<std::uint32_t>::max()) {
                throw std::invalid_argument("Wings binary is too large");
            }
            append_be_u32(output, static_cast<std::uint32_t>(term.bytes.size()));
            output.insert(output.end(), term.bytes.begin(), term.bytes.end());
            break;
        case term_kind_t::tuple:
            if (term.elements.size() > 255) {
                append_u8(output, 105);
                append_be_u32(output, static_cast<std::uint32_t>(term.elements.size()));
            }
            else {
                append_u8(output, 104);
                append_u8(output, static_cast<std::uint8_t>(term.elements.size()));
            }
            for (const term_t& element : term.elements) write_term(element, output);
            break;
        case term_kind_t::list:
            append_u8(output, 108);
            append_be_u32(output, static_cast<std::uint32_t>(term.elements.size()));
            for (const term_t& element : term.elements) write_term(element, output);
            append_u8(output, 106);
            break;
        case term_kind_t::string:
            throw std::invalid_argument("internal string terms cannot be written directly");
        case term_kind_t::nil:
            append_u8(output, 106);
            break;
        }
    }

    term_t string_term(const std::string& value) {
        std::vector<term_t> characters;
        characters.reserve(value.size());
        for (unsigned char ch : value) characters.push_back(integer_term(ch));
        return list_term(std::move(characters));
    }

    term_t vec3_term(const glm::vec3& value) {
        return tuple_term({
            real_term(value.x), real_term(value.y), real_term(value.z)
                          });
    }

    term_t property_term(const std::string& name, term_t value) {
        return tuple_term({ atom_term(name), std::move(value) });
    }

    term_t texture_term(const material_texture_t& texture) {
        return tuple_term({
            integer_term(texture.width),
            integer_term(texture.height),
            binary_term(texture.rgb)
                          });
    }

    term_t material_value_term(const material_value_t& value) {
        if (const auto* color = std::get_if<glm::vec3>(&value)) return vec3_term(*color);
        if (const auto* number = std::get_if<float>(&value)) return real_term(*number);
        if (const auto* boolean = std::get_if<bool>(&value)) {
            return atom_term(*boolean ? "true" : "false");
        }
        if (const auto* text = std::get_if<std::string>(&value)) return string_term(*text);
        const material_texture_t& texture = std::get<material_texture_t>(value);
        return texture_term(texture);
    }

    term_t material_term(const std::string& name, const material_t& material) {
        std::vector<term_t> properties{
            property_term("ambient", vec3_term(material.ambient)),
            property_term("diffuse", vec3_term(material.diffuse)),
            property_term("specular", vec3_term(material.specular)),
            property_term("shininess", real_term(material.shininess)),
            property_term("opacity", real_term(material.opacity)),
            property_term("twosided", atom_term(material.twosided ? "true" : "false"))
        };
        if (material.texture) {
            properties.push_back(property_term("diffuse_map", texture_term(*material.texture)));
        }
        else if (!material.diffuse_map.empty()) {
            properties.push_back(property_term("diffuse_map", string_term(material.diffuse_map)));
        }
        for (const material_attribute_t& attribute : material.attr) {
            properties.push_back(property_term(attribute.name,
                                               material_value_term(attribute.value)));
        }
        return tuple_term({ atom_term(name), list_term(std::move(properties)) });
    }

    std::vector<std::uint8_t> encode_vertices(const shape_t& shape,
                                              const std::map<int, int>& vertex_indices) {
        (void)vertex_indices;
        std::vector<std::uint8_t> bytes;
        bytes.reserve(shape.sh.vs.size() * 24);
        for (const auto& [vertex_id, vertex] : shape.sh.vs) {
            (void)vertex_id;
            const glm::vec4 transformed = shape.matrix * glm::vec4(vertex.pos, 1.0f);
            if (!std::isfinite(transformed.w) || std::fabs(transformed.w) < 1.0e-8f) {
                throw std::invalid_argument("Wings object transform produced an invalid vertex");
            }
            const std::array<double, 3> coordinates{
                transformed.x / transformed.w,
                transformed.y / transformed.w,
                transformed.z / transformed.w
            };
            for (double coordinate : coordinates) {
                if (!std::isfinite(coordinate)) {
                    throw std::invalid_argument("Wings object contains a non-finite vertex");
                }
                append_be_u64(bytes, std::bit_cast<std::uint64_t>(coordinate));
            }
        }
        return bytes;
    }

    std::vector<term_t> selection_property(const shape_t& shape,
                                           const st_t& state,
                                           const std::map<int, int>& vertex_indices,
                                           const std::map<int, int>& face_indices) {
        const auto selected = std::find_if(state.sel.begin(), state.sel.end(),
                                           [&shape](const selection_item_t& item) { return item.first == shape.id; });
        if (selected == state.sel.end()) return {};

        std::vector<term_t> values;
        if (state.selmode == "body") return { property_term("selected", list_term({})) };
        if (state.selmode == "vertex") {
            for (int vertex_id : selected->second) {
                const auto index = vertex_indices.find(vertex_id);
                if (index != vertex_indices.end()) values.push_back(integer_term(index->second));
            }
        }
        else if (state.selmode == "face") {
            for (int face_id : selected->second) {
                const auto index = face_indices.find(face_id);
                if (index != face_indices.end()) values.push_back(integer_term(index->second));
            }
        }
        else if (state.selmode == "edge") {
            for (int edge_id : selected->second) {
                const auto edge = shape.sh.es.find(edge_id);
                if (edge == shape.sh.es.end()) continue;
                const int first = vertex_indices.at(edge->second.vs);
                const int second = vertex_indices.at(edge->second.ve);
                values.push_back(tuple_term({
                    integer_term(std::min(first, second)),
                    integer_term(std::max(first, second))
                                            }));
            }
        }
        return { property_term("selected", list_term(std::move(values))) };
    }

    term_t shape_term(const shape_t& shape, const st_t& state,
                      const std::map<int, std::string>& material_names) {
        std::map<int, int> vertex_indices;
        int index = 0;
        for (const auto& [vertex_id, vertex] : shape.sh.vs) {
            (void)vertex;
            vertex_indices.emplace(vertex_id, index++);
        }
        std::map<int, int> face_indices;
        index = 0;
        for (const auto& [face_id, face] : shape.sh.fs) {
            (void)face;
            face_indices.emplace(face_id, index++);
        }

        std::vector<term_t> faces;
        for (const auto& [face_id, face] : shape.sh.fs) {
            const auto material_name = material_names.find(face.mat);
            if (material_name == material_names.end()) {
                throw std::invalid_argument("Wings face refers to an undefined material");
            }
            std::vector<term_t> vertices;
            for (int vertex_id : MeshEdge_face_cmd::ordered_face_vertices(face_id, shape.sh)) {
                const auto vertex = vertex_indices.find(vertex_id);
                if (vertex == vertex_indices.end()) {
                    throw std::logic_error("Wings face refers to a missing vertex");
                }
                vertices.push_back(integer_term(vertex->second));
            }
            faces.push_back(tuple_term({
                list_term({ atom_term(material_name->second) }),
                list_term(std::move(vertices))
                                       }));
        }

        std::set<edge_name_t> hard_edge_pairs;
        for (int edge_id : shape.sh.he) {
            const edge_t& edge = shape.sh.es.at(edge_id);
            int first = vertex_indices.at(edge.vs);
            int second = vertex_indices.at(edge.ve);
            if (first > second) std::swap(first, second);
            hard_edge_pairs.emplace(first, second);
        }
        std::vector<term_t> hard_edges;
        for (const edge_name_t& edge : hard_edge_pairs) {
            hard_edges.push_back(tuple_term({
                integer_term(edge.first), integer_term(edge.second)
                                            }));
        }

        std::vector<term_t> object_properties = selection_property(
            shape, state, vertex_indices, face_indices);
        return tuple_term({
            atom_term("object"),
            string_term(shape.name),
            tuple_term({
                atom_term("winged"),
                list_term(std::move(faces)),
                binary_term(encode_vertices(shape, vertex_indices)),
                list_term(std::move(hard_edges))
            }),
            list_term(std::move(object_properties))
                          });
    }

    std::vector<std::uint8_t> read_MeshEdge_data(const std::filesystem::path& path) {
        std::ifstream input(path, std::ios::binary);
        if (!input) throw std::runtime_error("could not open " + path.string());
        std::vector<std::uint8_t> file_data;
        char byte = 0;
        while (input.get(byte)) file_data.push_back(static_cast<std::uint8_t>(byte));
        if (input.bad() || file_data.size() < MeshEdge_header.size() + 4) {
            throw std::invalid_argument("truncated Wings file");
        }
        if (!std::equal(MeshEdge_header.begin(), MeshEdge_header.end(), file_data.begin())) {
            throw std::invalid_argument("not a native Wings file");
        }
        std::size_t offset = MeshEdge_header.size();
        const std::uint32_t data_size = read_be_u32(file_data, offset);
        if (data_size > maximum_term_size || file_data.size() - offset != data_size) {
            throw std::invalid_argument("invalid Wings file payload size");
        }
        return { file_data.begin() + offset, file_data.end() };
    }

    term_t read_MeshEdge_term(const std::vector<std::uint8_t>& data) {
        if (data.empty() || data[0] != 131) {
            throw std::invalid_argument("invalid Erlang term in Wings file");
        }
        if (data.size() >= 2 && data[1] == 80) {
            std::size_t size_offset = 2;
            const std::uint32_t uncompressed_size = read_be_u32(data, size_offset);
            std::vector<std::uint8_t> compressed(data.begin() + size_offset, data.end());
            const std::vector<std::uint8_t> body =
                inflate_zlib(compressed, uncompressed_size);
            std::vector<std::uint8_t> versioned;
            versioned.reserve(body.size() + 1);
            versioned.push_back(131);
            versioned.insert(versioned.end(), body.begin(), body.end());
            term_reader_t reader(versioned);
            term_t term = reader.read_versioned_term();
            if (!reader.at_end()) throw std::invalid_argument("trailing data in Wings term");
            return term;
        }
        term_reader_t reader(data);
        term_t term = reader.read_versioned_term();
        if (!reader.at_end()) throw std::invalid_argument("trailing data in Wings term");
        return term;
    }

    std::map<int, std::string> material_names_by_id(const st_t& state) {
        std::map<int, std::string> result;
        for (const auto& [name, material] : state.mat) {
            result.emplace(material.id, name);
        }
        return result;
    }

    term_t build_MeshEdge_term(const st_t& state) {
        const std::map<int, std::string> material_names =
            material_names_by_id(state);
        std::set<int> used_material_ids;
        const auto collect_materials = [&used_material_ids](
            const std::map<int, shape_t>& shapes) {
                for (const auto& [shape_id, shape] : shapes) {
                    (void)shape_id;
                    for (const auto& [face_id, face] : shape.sh.fs) {
                        (void)face_id;
                        used_material_ids.insert(face.mat);
                    }
                }
            };
        collect_materials(state.hidden);
        collect_materials(state.shapes);
        std::vector<term_t> materials;
        for (int id : used_material_ids) {
            const auto name = material_names.find(id);
            if (name == material_names.end()) {
                throw std::invalid_argument("Wings scene uses an undefined material");
            }
            const material_t& material = state.mat.at(name->second);
            materials.push_back(material_term(name->second, material));
        }

        std::vector<term_t> shapes;
        shapes.reserve(state.hidden.size() + state.shapes.size());
        const auto append_shapes = [&shapes, &state, &material_names](
            const std::map<int, shape_t>& objects) {
                for (const auto& [shape_id, shape] : objects) {
                    (void)shape_id;
                    shapes.push_back(shape_term(shape, state, material_names));
                }
            };
        append_shapes(state.hidden);
        append_shapes(state.shapes);

        std::vector<term_t> properties;
        if (!state.sel.empty()) properties.push_back(property_term(
            "selmode", atom_term(state.selmode)));
        return tuple_term({
            atom_term("wings"),
            integer_term(1),
            list_term(std::move(shapes)),
            list_term(std::move(materials)),
            list_term(std::move(properties))
                          });
    }

    std::vector<std::uint8_t> encode_MeshEdge_term(const term_t& term) {
        std::vector<std::uint8_t> data{ 131 };
        write_term(term, data);
        return data;
    }
    st_t import_file(const std::filesystem::path& path,
                     const st_t& current_state,
                     bool replace_scene) {
        const term_t root = read_MeshEdge_term(read_MeshEdge_data(path));
        if (root.kind != term_kind_t::tuple || root.elements.size() < 3 ||
            term_atom(root.elements[0]) != "wings") {
            throw std::invalid_argument("corrupt native Wings file");
        }
        const int version = term_integer(root.elements[1]);
        if (version == 0 && root.elements.size() == 3) {
            return import_v0(root, current_state, path, replace_scene);
        }
        if (version != 1 || root.elements.size() != 5) {
            throw std::invalid_argument("unsupported native Wings file version");
        }
        return import_v1(root, current_state, path, replace_scene);
    }

    void export_file(const std::filesystem::path& path,
                     const st_t& state) {
        if (path.empty()) throw std::invalid_argument("empty filename");
        const std::vector<std::uint8_t> data =
            encode_MeshEdge_term(build_MeshEdge_term(state));
        if (data.size() > std::numeric_limits<std::uint32_t>::max()) {
            throw std::invalid_argument("Wings scene is too large");
        }

        std::ofstream output(path, std::ios::binary);
        if (!output) throw std::runtime_error("could not open " + path.string());
        output.write(reinterpret_cast<const char*>(MeshEdge_header.data()),
                     static_cast<std::streamsize>(MeshEdge_header.size()));
        std::vector<std::uint8_t> size;
        append_be_u32(size, static_cast<std::uint32_t>(data.size()));
        output.write(reinterpret_cast<const char*>(size.data()),
                     static_cast<std::streamsize>(size.size()));
        output.write(reinterpret_cast<const char*>(data.data()),
                     static_cast<std::streamsize>(data.size()));
        output.flush();
        if (!output) throw std::runtime_error("failed while writing " + path.string());
    }
}

