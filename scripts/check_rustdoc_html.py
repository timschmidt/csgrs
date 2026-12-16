"""Check rendered Rustdoc introductions on inlined re-export pages."""

from html.parser import HTMLParser


class Introduction(HTMLParser):
    """Collect the visible text of an item's first Rustdoc paragraph."""

    def __init__(self):
        """Wait for the item's documentation before collecting paragraph text."""
        super().__init__()
        self.in_docs = False
        self.in_paragraph = False
        self.done = False
        self.text = []

    def handle_starttag(self, tag, attrs):
        """Only the item's own description can supply its introduction."""
        if tag == "details" and "top-doc" in dict(attrs).get("class", "").split():
            self.in_docs = True
        if self.in_docs and not self.done and tag == "p":
            self.in_paragraph = True

    def handle_data(self, data):
        """Include text inside links and inline code in reading order."""
        if self.in_paragraph:
            self.text.append(data)

    def handle_endtag(self, tag):
        """Ignore fields and methods following the item introduction."""
        if self.in_paragraph and tag == "p":
            self.in_paragraph = False
            self.done = True
        if tag == "details":
            self.in_docs = False


def check_introduction(page):
    """Report an absent or repeated opening block, ignoring inline HTML markup."""
    intro = Introduction()
    intro.feed(page.read_text())
    intro.close()
    lines = [line.strip() for line in "".join(intro.text).splitlines() if line.strip()]
    if not lines:
        return f"{page} has no introduction"
    elif any(lines[:n] == lines[n : 2 * n] for n in range(1, len(lines) // 2 + 1)):
        return f"{page} repeats its introduction"
    return None
