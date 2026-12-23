#include "robot_planner/nl/text.hpp"

#include <algorithm>
#include <cctype>
#include <map>
#include <set>

namespace robot_planner::nl
{
namespace
{

std::u32string decode(const std::string & s, std::vector<std::size_t> * offsets = nullptr)
{
  std::u32string out;
  std::size_t i = 0;
  while (i < s.size()) {
    const auto c = static_cast<unsigned char>(s[i]);
    std::size_t n = c < 0x80 ? 1 : (c >> 5) == 0x6 ? 2 : (c >> 4) == 0xE ? 3 : (c >> 3) == 0x1E ? 4 : 1;
    if (i + n > s.size()) {
      n = 1;
    }
    char32_t cp = n == 1 ? c : n == 2 ? (c & 0x1F) : n == 3 ? (c & 0x0F) : (c & 0x07);
    for (std::size_t k = 1; k < n; ++k) {
      cp = (cp << 6) | (static_cast<unsigned char>(s[i + k]) & 0x3F);
    }
    if (offsets) {
      offsets->push_back(i);
    }
    out.push_back(cp);
    i += n;
  }
  if (offsets) {
    offsets->push_back(s.size());
  }
  return out;
}

std::string encode(const std::u32string & s)
{
  std::string out;
  for (char32_t cp : s) {
    if (cp < 0x80) {
      out += static_cast<char>(cp);
    } else if (cp < 0x800) {
      out += static_cast<char>(0xC0 | (cp >> 6));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    } else if (cp < 0x10000) {
      out += static_cast<char>(0xE0 | (cp >> 12));
      out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    } else {
      out += static_cast<char>(0xF0 | (cp >> 18));
      out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
      out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    }
  }
  return out;
}

bool isLetter(char32_t c)
{
  return (c >= U'a' && c <= U'z') || (c >= U'A' && c <= U'Z') ||
         (c >= 0xC0 && c <= 0x24F && c != 0xD7 && c != 0xF7) || (c >= 0x400 && c <= 0x4FF);
}

char32_t lower(char32_t c)
{
  if (c >= U'A' && c <= U'Z') {return c + 32;}
  if (c >= 0x410 && c <= 0x42F) {return c + 0x20;}   // А-Я
  if (c >= 0x400 && c <= 0x40F) {return c + 0x50;}   // Ѐ-Џ, Ё
  if (c >= 0xC0 && c <= 0xDE && c != 0xD7) {return c + 0x20;}
  // Latin Extended-A (Polish, Latvian, Czech, Serbian Latin...): upper case is the even code,
  // except the odd-paired block 0x139..0x148 and 0x179..0x17E.
  if ((c >= 0x100 && c <= 0x137) || (c >= 0x14A && c <= 0x177)) {return (c % 2 == 0) ? c + 1 : c;}
  if ((c >= 0x139 && c <= 0x148) || (c >= 0x179 && c <= 0x17E)) {return (c % 2 == 1) ? c + 1 : c;}
  return c;
}

const std::set<std::string> & stopWords()
{
  static const std::set<std::string> s = {
    "на", "в", "во", "и", "к", "ко", "за", "из", "до", "по", "с", "со", "от", "у", "о", "об", "а", "но",
    "или", "потом", "затем", "после", "там", "тут", "туда", "сюда", "её", "ее", "его", "их", "им", "ей",
    "мне", "меня", "нам", "нас", "то", "это", "этот", "эта", "где", "что", "как", "пожалуйста", "теперь",
    "сейчас", "сначала", "the", "a", "an", "to", "and", "then", "of", "in", "on", "at", "for", "from",
    "me", "her", "him", "it", "there", "please", "now", "first"};
  return s;
}

std::vector<std::u32string> endings()
{
  static const char * list[] = {
    "а", "я", "у", "ю", "е", "о", "ы", "и", "ь", "й", "ом", "ем", "ам", "ям", "ах", "ях", "ой", "ей",
    "ий", "ый", "ая", "яя", "ую", "юю", "ое", "ее", "ие", "ые", "ого", "ему", "ому", "ыми", "ими", "ами",
    "ями", "ию", "ия", "ии", "ье", "ья", "ов", "ев", "ок", "ией", "ием", "иям", "иями", "иях", "ью", "s",
    "es"};
  std::vector<std::u32string> out;
  for (const char * e : list) {
    out.push_back(decode(e));
  }
  std::stable_sort(out.begin(), out.end(), [](const auto & a, const auto & b) {return a.size() > b.size();});
  return out;
}

}  // namespace

std::vector<WordSpan> wordSpans(const std::string & text)
{
  std::vector<std::size_t> off;
  const auto u = decode(text, &off);
  std::vector<WordSpan> out;
  std::size_t i = 0;
  while (i < u.size()) {
    if (!isLetter(u[i])) {
      ++i;
      continue;
    }
    std::size_t j = i;
    std::u32string w;
    while (j < u.size() && isLetter(u[j])) {
      w.push_back(lower(u[j]));
      ++j;
    }
    out.push_back({encode(w), off[i], off[j]});
    i = j;
  }
  return out;
}

std::vector<std::string> words(const std::string & text)
{
  std::vector<std::string> out;
  for (auto & s : wordSpans(text)) {
    out.push_back(std::move(s.word));
  }
  return out;
}

std::string toLower(const std::string & text)
{
  auto u = decode(text);
  for (auto & c : u) {
    c = lower(c);
  }
  return encode(u);
}

bool isAscii(const std::string & text)
{
  return std::all_of(text.begin(), text.end(), [](char c) {return static_cast<unsigned char>(c) < 0x80;});
}

std::size_t charCount(const std::string & text) {return decode(text).size();}

std::string stem(const std::string & word)
{
  static const auto ends = endings();
  const auto w = decode(toLower(word));
  for (const auto & e : ends) {
    if (w.size() >= e.size() + 3 && w.compare(w.size() - e.size(), e.size(), e) == 0) {
      return encode(w.substr(0, w.size() - e.size()));
    }
  }
  return encode(w);
}

bool stemsMatch(const std::string & a, const std::string & b)
{
  if (a == b) {
    return true;
  }
  const auto ua = decode(a), ub = decode(b);
  std::size_t n = 0;
  while (n < ua.size() && n < ub.size() && ua[n] == ub[n]) {
    ++n;
  }
  if (n >= 5) {
    return true;
  }
  // Latin-script languages (Polish, Latvian, Serbian, German) change longer endings than the
  // Russian stemmer strips: biuro/biurze, virtuve/virtuvē. Four shared letters suffice
  // when both words are longer than that.
  const bool latin = !ua.empty() && ua[0] < 0x400 && !ub.empty() && ub[0] < 0x400;
  return latin && n >= 4 && ua.size() >= 5 && ub.size() >= 5;
}

std::string translit(const std::string & text)
{
  static const std::map<char32_t, std::string> table = {
    {U'а', "a"}, {U'б', "b"}, {U'в', "v"}, {U'г', "g"}, {U'д', "d"}, {U'е', "e"}, {U'ё', "e"},
    {U'ж', "zh"}, {U'з', "z"}, {U'и', "i"}, {U'й', "i"}, {U'к', "k"}, {U'л', "l"}, {U'м', "m"},
    {U'н', "n"}, {U'о', "o"}, {U'п', "p"}, {U'р', "r"}, {U'с', "s"}, {U'т', "t"}, {U'у', "u"},
    {U'ф', "f"}, {U'х', "kh"}, {U'ц', "ts"}, {U'ч', "ch"}, {U'ш', "sh"}, {U'щ', "shch"}, {U'ъ', ""},
    {U'ы', "y"}, {U'ь', ""}, {U'э', "e"}, {U'ю', "yu"}, {U'я', "ya"},
    // Serbian/Ukrainian Cyrillic
    {U'ђ', "dj"}, {U'ј', "j"}, {U'љ', "lj"}, {U'њ', "nj"}, {U'ћ', "c"}, {U'џ', "dz"}, {U'і', "i"}, {U'ї', "i"},
    {U'є', "e"}, {U'ґ', "g"},
    // Latin with diacritics: German, Polish, Latvian, Serbian Latin, French...
    {U'à', "a"}, {U'á', "a"}, {U'â', "a"}, {U'ä', "a"}, {U'å', "a"}, {U'ā', "a"}, {U'ą', "a"}, {U'æ', "ae"},
    {U'ç', "c"}, {U'ć', "c"}, {U'č', "c"}, {U'ď', "d"}, {U'đ', "dj"}, {U'è', "e"}, {U'é', "e"}, {U'ê', "e"},
    {U'ë', "e"}, {U'ē', "e"}, {U'ę', "e"}, {U'ě', "e"}, {U'ģ', "g"}, {U'ì', "i"}, {U'í', "i"}, {U'î', "i"},
    {U'ï', "i"}, {U'ī', "i"}, {U'ķ', "k"}, {U'ļ', "l"}, {U'ł', "l"}, {U'ñ', "n"}, {U'ń', "n"}, {U'ņ', "n"},
    {U'ň', "n"}, {U'ò', "o"}, {U'ó', "o"}, {U'ô', "o"}, {U'ö', "o"}, {U'ø', "o"}, {U'ō', "o"}, {U'ř', "r"},
    {U'ś', "s"}, {U'š', "s"}, {U'ß', "ss"}, {U'ť', "t"}, {U'ù', "u"}, {U'ú', "u"}, {U'û', "u"}, {U'ü', "u"},
    {U'ū', "u"}, {U'ů', "u"}, {U'ý', "y"}, {U'ź', "z"}, {U'ż', "z"}, {U'ž', "z"}};
  std::string out;
  for (char32_t c : decode(text)) {
    const char32_t l = lower(c);
    auto it = table.find(l);
    if (it != table.end()) {
      std::string t = it->second;
      if (l != c && !t.empty()) {
        t[0] = static_cast<char>(t[0] - 32);
      }
      out += t;
    } else if (c < 0x80 && (std::isalnum(static_cast<int>(c)) || c == U'_')) {
      out += static_cast<char>(c);
    } else {
      out += '_';
    }
  }
  // collapse and trim underscores
  std::string clean;
  for (char ch : out) {
    if (ch == '_' && (clean.empty() || clean.back() == '_')) {
      continue;
    }
    clean += ch;
  }
  while (!clean.empty() && clean.back() == '_') {
    clean.pop_back();
  }
  return clean;
}

bool isStopWord(const std::string & word) {return stopWords().count(word) > 0;}

bool isPreposition(const std::string & word)
{
  static const std::set<std::string> s = {"на", "в", "во", "к", "ко", "за", "из", "до", "по", "с", "со", "от",
    "у", "о", "об", "to", "into", "at", "in", "from"};
  return s.count(word) > 0;
}

bool isMotionPreposition(const std::string & word)
{
  static const std::set<std::string> s = {"на", "в", "во", "к", "ко", "до", "за", "to", "into"};
  return s.count(word) > 0;
}

bool isCancel(const std::string & text)
{
  const std::string t = toLower(text);
  for (const char * k : {"не знаю", "неважно", "не важно", "отмена", "забудь", "cancel", "never mind",
      "nevermind", "don't know", "dont know"})
  {
    if (t.find(k) != std::string::npos) {
      return true;
    }
  }
  return false;
}

std::string fromQwerty(const std::string & text)
{
  static const std::string en = "qwertyuiop[]asdfghjkl;'zxcvbnm,.`QWERTYUIOP{}ASDFGHJKL:\"ZXCVBNM<>~";
  static const std::u32string ru =
    U"йцукенгшщзхъфывапролджэячсмитьбюёЙЦУКЕНГШЩЗХЪФЫВАПРОЛДЖЭЯЧСМИТЬБЮЁ";
  std::u32string out;
  for (char c : text) {
    const auto p = en.find(c);
    out += p == std::string::npos ? static_cast<char32_t>(static_cast<unsigned char>(c)) : ru[p];
  }
  return encode(out);
}

std::u32string decodeU(const std::string & w) {return decode(w);}

bool hasActionVerb(const std::string & text)
{
  static const char * stems[] = {"поезж", "езжа", "езжай", "съезд", "съезжа", "заед", "заезж", "доед", "доезж",
    "подъед", "подъезж", "отъед", "переед", "выезж", "выед", "едь", "иди", "сход", "дойди", "доберись",
    "добер", "направ", "отправ", "верни", "возвра", "двигай", "кати", "кат", "отвез", "привез", "перевез",
    "принес", "принеси", "отнес", "отнеси", "достав", "найди", "ищи", "поищ", "проверь", "объезд",
    "объехать", "посети", "патрул", "следуй", "жди", "подожди", "встань", "стой", "остановись", "сгоняй",
    "смотай", "go", "drive", "head", "move", "return", "bring", "take", "fetch", "visit", "find", "patrol",
    "follow", "wait", "stop", "park", "come"};
  const auto ws = words(text);
  for (const auto & w : ws) {
    for (const char * s : stems) {
      if (w.rfind(s, 0) == 0) {
        return true;
      }
    }
  }
  // Imperative among the first words: -й/-йте, -и/-ите, -ь/-ьте ("сфотографируй", "включи").
  static const std::set<std::string> talk = {"скажи", "расскажи", "ответь", "объясни", "покажи", "назови",
    "напомни", "подскажи", "посчитай", "пошути", "спой", "переведи", "опиши", "перечисли", "повтори",
    "tell", "say", "explain", "show", "describe", "list", "repeat"};
  static const std::set<std::string> not_verbs = {"и", "ли", "или", "мой", "твой", "свой", "какой", "такой",
    "другой", "который", "чей", "мои", "твои", "свои", "ты", "вы", "они", "привет", "пожалуйста", "эти",
    "те", "все", "мне", "тебе", "себе", "день", "очень", "есть", "нет", "уже", "ещё", "еще", "здесь",
    "сейчас", "теперь", "потом", "опять", "ну", "а", "кстати"};
  auto u = [](const std::string & w) {return decodeU(w);};
  std::size_t checked = 0;
  for (const auto & w : ws) {
    if (w == "ну" || w == "а" || w == "пожалуйста" || w == "так" || w == "давай") {
      continue;  // fillers before the verb
    }
    if (++checked > 1) {  // the imperative opens the command
      break;
    }
    if (talk.count(w) || not_verbs.count(w) || charCount(w) < 4) {
      continue;
    }
    const auto s = u(w);
    const auto ends = [&](const std::u32string & e) {
        return s.size() > e.size() && s.compare(s.size() - e.size(), e.size(), e) == 0;
      };
    if (ends(U"й") || ends(U"йте") || ends(U"ите") || ends(U"ьте") || ends(U"ь") ||
      (ends(U"и") && !ends(U"ии") && !ends(U"ки") && !ends(U"ги")))
    {
      return true;
    }
  }
  return false;
}

bool isQuestion(const std::string & text)
{
  if (text.find('?') != std::string::npos) {
    return true;
  }
  static const std::set<std::string> qw = {
    "сколько", "где", "когда", "кто", "что", "какой", "какая", "какое", "какие", "каков", "почему",
    "зачем", "куда", "откуда", "чей", "чья", "чьё", "ли",
    "how", "what", "where", "who", "which", "when", "why", "whose", "is", "are", "do", "does", "can"};
  auto ws = words(text);
  // Skip leading fillers: "ну", "а", "и", "скажи", "tell me".
  std::size_t i = 0;
  while (i < ws.size() && (ws[i] == "ну" || ws[i] == "а" || ws[i] == "и" || ws[i] == "скажи" ||
    ws[i] == "подскажи" || ws[i] == "tell" || ws[i] == "me" || ws[i] == "so"))
  {
    ++i;
  }
  if (i < ws.size() && qw.count(ws[i])) {
    return true;
  }
  // Unambiguous question words anywhere: "ну на роботе сколько заряда".
  static const std::set<std::string> strong = {
    "сколько", "где", "почему", "зачем", "когда", "какой", "какая", "какое", "какие", "ли",
    "how", "where", "why", "which"};
  return std::any_of(ws.begin(), ws.end(), [](const std::string & w) {return strong.count(w) > 0;});
}

}  // namespace robot_planner::nl
