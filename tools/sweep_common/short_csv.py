"""Strict CSV input for the short-call readers."""
import csv
from contextlib import contextmanager


@contextmanager
def table(path, header):
    """Report the source line for both CSV errors and rejected observations."""
    with open(path, newline="", encoding="utf-8") as file:
        reader = csv.reader(file, strict=True)
        try:
            if next(reader, None) != header:
                raise ValueError("wrong header")
            yield reader
        except (ValueError, csv.Error) as error:
            raise ValueError(f"{path}:{reader.line_num}: {error}") from error
