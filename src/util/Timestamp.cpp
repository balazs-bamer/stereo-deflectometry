#include "Timestamp.h"

#include <cstddef>
#include <format>


namespace deflectometry {

namespace {

// The value of the aCount characters of aText from aPosition, which must all be decimal digits, or -1.
int digits(std::string const& aText, std::size_t const aPosition, std::size_t const aCount) {
    int result = 0;
    for(std::size_t i = aPosition; i < aPosition + aCount; ++i) {
        if(aText[i] < '0' || aText[i] > '9') {
            return -1;
        }
        else {} // nothing to do
        result = result * 10 + (aText[i] - '0');
    }
    return result;
}

} // namespace

// YYYY-MM-DDThh:mm:ss is 19 characters, then Z, or + or -, hh:mm.
Timestamp Timestamp::read(YAML::Node const& aNode) {
    std::string const text = aNode.IsScalar() ? aNode.Scalar() : std::string();
    bool const        utc  = text.size() == 20u && text[19] == 'Z';
    bool const        zone = text.size() == 25u && (text[19] == '+' || text[19] == '-') && text[22] == ':';
    if(!(utc || zone) || text[4] != '-' || text[7] != '-' || text[10] != 'T' || text[13] != ':' || text[16] != ':') {
        throw YAML::RepresentationException(aNode.Mark(),
                                            "Date must look like 2026-12-05T18:49:57+01:00 or 2026-12-05T17:49:57Z");
    }
    else {} // nothing to do
    int const year          = digits(text, 0u, 4u);
    int const month         = digits(text, 5u, 2u);
    int const day           = digits(text, 8u, 2u);
    int const hour          = digits(text, 11u, 2u);
    int const minute        = digits(text, 14u, 2u);
    int const second        = digits(text, 17u, 2u);
    int const offsetHours   = zone ? digits(text, 20u, 2u) : 0;
    int const offsetMinutes = zone ? digits(text, 23u, 2u) : 0;
    std::chrono::year_month_day const date{std::chrono::year{year}, std::chrono::month{static_cast<unsigned>(month)},
                                           std::chrono::day{static_cast<unsigned>(day)}};
    if(year < 0 || month < 0 || day < 0 || !date.ok() || hour < 0 || hour > 23 || minute < 0 || minute > 59 ||
       second < 0 || second > 59 || offsetHours < 0 || offsetHours > 23 || offsetMinutes < 0 || offsetMinutes > 59) {
        throw YAML::RepresentationException(aNode.Mark(), "Date or time out of range: " + text);
    }
    else {} // nothing to do
    Timestamp result;
    result.mOffset = std::chrono::hours{offsetHours} + std::chrono::minutes{offsetMinutes};
    if(zone && text[19] == '-') {
        result.mOffset = -result.mOffset;
    }
    else {} // nothing to do
    result.mTime = std::chrono::sys_days{date} + std::chrono::hours{hour} + std::chrono::minutes{minute} +
                   std::chrono::seconds{second} - result.mOffset;
    return result;
}

std::string Timestamp::toString() const {
    auto const offset = mOffset < std::chrono::minutes::zero() ? -mOffset : mOffset;
    return std::format("{:%FT%T}{}{:02}:{:02}", mTime + mOffset, mOffset < std::chrono::minutes::zero() ? '-' : '+',
                       offset.count() / 60, offset.count() % 60);
}

} // namespace deflectometry
