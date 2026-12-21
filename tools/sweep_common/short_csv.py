"""Strict CSV input for the short-call readers."""
import csv
from contextlib import contextmanager


@contextmanager
def table(path, header, *others):
    """Report the source line for both CSV errors and rejected observations. With several headers
    given, a file carries one of them and every row has that header's width (with one, each
    reader checks its own rows)."""
    with open(path, newline="", encoding="utf-8") as file:
        reader = csv.reader(file, strict=True)
        try:
            found = next(reader, None)
            if found not in (header, *others):
                raise ValueError("wrong header")
            yield rows(reader, len(found)) if others else reader
        except (ValueError, csv.Error) as error:
            raise ValueError(f"{path}:{reader.line_num}: {error}") from error


def rows(reader, width):
    for fields in reader:
        if len(fields) != width:
            raise ValueError("wrong column count")
        yield fields
