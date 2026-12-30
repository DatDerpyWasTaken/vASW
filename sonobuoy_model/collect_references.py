"""Collect reference photos of sonobuoys, with who made each and its licence, into reference/.

From Wikimedia Commons, from single DVIDS pages (public domain, listed below) and
from patent drawings. DVIDS asks programs not to use its search, so its pages are
listed by hand.
"""
import json, os, re, ssl, sys, time, urllib.parse, urllib.request
import certifi

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "reference")
API = "https://commons.wikimedia.org/w/api.php?"
SEARCHES = ("sonobuoy", "sonobuoys", "sonobouy", "sonobouys", "\"sonar buoy\"", "\"sonar buoys\"", "sonarbuoy", "\"SSQ-53\"", "\"SSQ-62\"", "\"SSQ-36\"", "Sonoboje",
            "\"air-dropped\" buoy parachute", "AXBT", "\"expendable bathythermograph\"")
DVIDS = (535248, 3542070, 8347035, 8347036, 8546358, 8804124, 8804118, 6477042, 6780872, 7353376, 6076223, 7385609, 7087785, 5172620, 1093032,
         9564663, 9564660, 6742575, 1597594, 1900966)
PATENTS = ("US4423660A", "US5456427A", "US5469407A")
CONTEXT = ssl.create_default_context(cafile=certifi.where())
plain = lambda text: re.sub(r"\s+", " ", re.sub(r"<[^>]+>", " ", str(text))).strip()


def get(url):
    for wait in (0.7, 5, 20, 45):  # Wikimedia turns away anyone who hurries
        time.sleep(wait)
        try:
            return urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "reference-photo-collector/1.0"}), timeout=25, context=CONTEXT).read()
        except OSError as exc:
            problem = exc
    raise problem


def ask(**query):
    return json.loads(get(API + urllib.parse.urlencode({"action": "query", "format": "json", **query}))).get("query", {})


def commons():
    titles = {}
    for words in SEARCHES:
        for item in ask(list="search", srnamespace=6, srsearch=words, srlimit=200).get("search", []):
            titles.setdefault(item["title"])
    for item in ask(list="categorymembers", cmtitle="Category:Sonobuoys", cmtype="file", cmlimit=300).get("categorymembers", []):
        titles.setdefault(item["title"])
    titles = [t for t in titles if re.search(r"\.(jpe?g|png|gif)$", t, re.I)]
    print(len(titles), "Commons files found")
    for start in range(0, len(titles), 40):
        pages = ask(prop="imageinfo", titles="|".join(titles[start:start + 40]), iiprop="url|extmetadata", iiurlwidth=1280).get("pages", {})
        for page in pages.values():
            info = (page.get("imageinfo") or [None])[0]
            if not info:
                continue
            meta = info.get("extmetadata", {})
            about = plain(meta.get("ImageDescription", {}).get("value", ""))
            if re.search(r"son[ao]r?[- ]?bu?o[uy]+|sonob|SSQ-?\d|bathythermograph|AXBT", page["title"] + " " + about, re.I):
                yield {"title": page["title"][5:], "url": info.get("thumburl") or info["url"], "page": info.get("descriptionurl"), "by": plain(meta.get("Artist", {}).get("value", ""))[:80],
                       "licence": plain(meta.get("LicenseShortName", {}).get("value", "")), "about": about[:400]}


def others():
    for number in DVIDS:
        try:
            text = get(f"https://www.dvidshub.net/image/{number}").decode("utf-8", "replace")
            url = re.search(r'https://[^"]+/thumbs/photos/[^"]+/1000w_q95\.jpg', text).group(0)
            tag = lambda name: plain((re.search(rf'<meta (?:property|name)="{name}" content="([^"]*)"', text) or [None, ""])[1])
            yield {"title": f"DVIDS {number} {tag('og:title')}", "url": url, "page": f"https://www.dvidshub.net/image/{number}", "by": "US military, DVIDS", "licence": "Public domain", "about": tag("og:description")[:400]}
        except Exception as exc:
            print("DVIDS", number, exc)
    for patent in PATENTS:
        try:
            text = get(f"https://patents.google.com/patent/{patent}/en").decode("utf-8", "replace")
            for index, url in enumerate(dict.fromkeys(re.findall(r'https://patentimages[^"]+drawings-page-\d+\.png', text))):
                yield {"title": f"Patent {patent} sheet {index}", "url": url, "page": f"https://patents.google.com/patent/{patent}/en", "by": "US Patent Office", "licence": "Patent drawing", "about": ""}
        except Exception as exc:
            print(patent, exc)


def fetch(row):
    name = re.sub(r"[^A-Za-z0-9]+", "_", re.sub(r"\.\w{3,4}$", "", row["title"]))[:90].strip("_")
    try:
        path = next((os.path.join(HERE, name + end) for end in (".jpg", ".png", ".gif") if os.path.exists(os.path.join(HERE, name + end))), None)
        if path is None:
            data = get(row["url"])
            end = ".jpg" if data[:2] == b"\xff\xd8" else ".png" if data[:4] == b"\x89PNG" else ".gif" if data[:3] == b"GIF" else None
            if end is None:
                return None
            path = os.path.join(HERE, name + end)
            with open(path, "wb") as file:
                file.write(data)
        return dict(row, file=os.path.basename(path))
    except Exception as exc:
        print("skipped", name, exc)


if __name__ == "__main__":
    os.makedirs(HERE, exist_ok=True)
    part = sys.argv[1]  # "others" or "commons"
    kept = []
    for row in {"others": others, "commons": commons}[part]():
        row = fetch(row)
        if row:
            kept.append(row)
            with open(os.path.join(HERE, f"sources_{part}.json"), "w", encoding="utf-8") as file:
                json.dump(kept, file, indent=1, ensure_ascii=False)
    print(len(kept), "saved from", part)
