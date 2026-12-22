// Word handling for operator phrases (Russian and English): UTF-8 aware lower-casing,
// word splitting, a crude suffix stemmer and Russian -> Latin transliteration.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace robot_planner::nl
{

struct WordSpan
{
  std::string word;    // lower-cased
  std::size_t begin;   // byte offsets in the original text
  std::size_t end;
};

// Runs of letters (Latin, Latin-1, Cyrillic), lower-cased.
std::vector<WordSpan> wordSpans(const std::string & text);
std::vector<std::string> words(const std::string & text);

std::string toLower(const std::string & text);
bool isAscii(const std::string & text);
std::size_t charCount(const std::string & text);  // UTF-8 code points

// Strip one common Russian/English ending, keeping at least 3 letters: базу, база -> баз.
std::string stem(const std::string & word);
// Same stem, or a common prefix of at least 5 letters (зарядная ~ зарядка).
bool stemsMatch(const std::string & a, const std::string & b);

// ASCII label from a name: "Мария" -> "Mariya", "зарядная станция" -> "zaryadnaya_stantsiya".
std::string translit(const std::string & text);

bool isStopWord(const std::string & word);
bool isPreposition(const std::string & word);
bool isMotionPreposition(const std::string & word);
// "не знаю", "отмена", "never mind"...: the operator gives up on a question.
bool isCancel(const std::string & text);
// A question rather than a command: "?" or a leading question word (сколько, где, what...),
// e.g. "сколько заряда в батарее" is not a request to go somewhere.
bool isQuestion(const std::string & text);
// Text typed with the English keyboard layout read as Russian: "f rfrbt" -> "а какие".
std::string fromQwerty(const std::string & text);
// A command to act: a motion verb ("съезди", "отвези", "go", "bring"...) or any imperative
// at the start ("сфотографируй", "включи", "осмотри"), except talking ones ("расскажи",
// "объясни", "скажи", "покажи"), which ask for words, not for a trip.
bool hasActionVerb(const std::string & text);

}  // namespace robot_planner::nl
