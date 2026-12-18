"""Independent exact-rational checks of retained scalar-probe responses."""
from fractions import Fraction
import re


ENCODING = 'signed-numerator/positive-denominator-v1'


# Fixed schema of directed_scalar_probe. Do not let a partial --list
# response silently redefine the search or its independent replay.
QUERIES = ('normal_form', 'affine_det3', 'sign_zero', 'sign_256', 'interval_64', 'interval_256')
REPRESENTATIONS = {
    'One': 'ExactRational',
    **dict.fromkeys(('Pi', 'PiPow', 'PiInv'), 'PiLike'),
    **dict.fromkeys(('PiExp', 'PiInvExp', 'Exp', 'Pow10', 'Pow2'), 'ExpLike'),
    **dict.fromkeys(('PiSqrt', 'Sqrt'), 'SqrtLike'),
    **dict.fromkeys(('ConstProduct', 'ConstOffset', 'ConstProductSqrt'), 'ProductConstant'),
    **dict.fromkeys(('Ln', 'LnAffine', 'LnProduct', 'Log10', 'Log2'), 'LogLike'),
    **dict.fromkeys(('SinPi', 'TanPi'), 'TrigExact'),
    'Irrational': 'ComputableOpaque',
}


def validate_inventory(listing):
    """Require every private class exactly once, with the expected public kind and query order."""
    rows = listing['representations']
    names = [row['name'] for row in rows]
    if (listing['queries'] != list(QUERIES) or len(names) != len(REPRESENTATIONS)
            or set(names) != REPRESENTATIONS.keys()
            or any(row['actual_class'] != row['name'] or row.get('kind') != REPRESENTATIONS[row['name']]
                   for row in rows)):
        raise ValueError('probe inventory changed')
    return listing['queries'], sorted(names)


def check_input(value, expected):
    """Check the exact eight-byte Rust input even when JSON numbers compare equal across types."""
    for request in (value, expected):
        if not isinstance(request, dict) or set(request) != {'bucket', 'genome'}:
            raise ValueError('expected a certificate bucket and eight-byte genome')
        genome = request['genome']
        if (not isinstance(request['bucket'], str) or request['bucket'] not in REPRESENTATIONS
                or not isinstance(genome, list) or len(genome) != 8
                or any(type(byte) is not int or not 0 <= byte < 256 for byte in genome)):
            raise ValueError('invalid certificate bucket or eight-byte genome')
    if value != expected:
        raise ValueError('probe changed the retained input identity')


def is_u64(value):
    """Report whether a JSON field can represent a Rust unsigned 64-bit integer directly."""
    return type(value) is int and 0 <= value < 2**64


def check_trace(sample):
    """Require all rational counters and the sorted, text-merged dispatch rows from take_trace."""
    stats = sample.get('rational')
    if (not isinstance(stats, dict) or set(stats) != {'temporaries', 'reductions', 'gcds', 'peak_operand_bits'}
            or not all(map(is_u64, stats.values()))):
        raise ValueError('invalid rational counters')
    if not isinstance(sample.get('dispatch'), list):
        raise ValueError('invalid dispatch trace')
    previous = None
    for row in sample['dispatch']:
        if not isinstance(row, dict):
            raise ValueError('expected a dispatch row')
        labels = tuple(row.get(name) for name in ('layer', 'operation', 'path'))
        if (not all(isinstance(label, str) for label in labels)
                or (previous is not None and labels <= previous) or not is_u64(row.get('count'))):
            raise ValueError('invalid dispatch row or order')
        previous = labels


def fraction(text):
    if not isinstance(text, str) or not re.fullmatch(r'-?(?:0|[1-9][0-9]*)/[1-9][0-9]*', text):
        raise ValueError('invalid signed-numerator/positive-denominator fraction')
    return Fraction(text)


def intersect(lo, hi, a, b):
    """Keep the common closed range across all answers for one exact scalar."""
    lo, hi = max(lo, a), min(hi, b)
    if lo > hi:
        raise ValueError('inconsistent scalar enclosures or normal forms')
    return lo, hi


def validate_response(response, input_value, cases):
    """Return medians only if the reference, samples and cache facts are consistent."""
    if response.get('status') != 'ok' or type(response.get('schema')) is not int or response['schema'] != 1:
        raise ValueError('probe did not report a successful schema-1 response')
    if response.get('rational_encoding') != ENCODING:
        raise ValueError('probe rational wire encoding is missing or unsupported')
    check_input(response['recipe']['input'], input_value)
    lo, hi = map(fraction, response['oracle']['interval'])
    if not lo <= hi or not (lo > 0 or hi < 0):
        raise ValueError('independent oracle did not isolate a nonzero sign')
    expected_sign = 'Positive' if lo > 0 else 'Negative'
    if response['oracle']['sign'] != expected_sign:
        raise ValueError('oracle sign disagrees with its exact rational bounds')
    bits = response['oracle']['precision_bits']
    if type(bits) is not int or bits != 1024 or response.get('cache_contract_checked') is not True:
        raise ValueError('probe omitted a declared correctness check')
    if tuple(cases) != QUERIES or tuple(row['query'] for row in response['queries']) != QUERIES:
        raise ValueError('probe query inventory changed')
    scores = {}
    for row in response['queries']:
        samples = row['samples']
        if len(samples) != 3 or any(type(s['sample']) is not int or s['sample'] != i
                                    for i, s in enumerate(samples)):
            raise ValueError('missing or reordered timing samples')
        times = [sample['elapsed_ns'] for sample in samples]
        if not all(map(is_u64, times)):
            raise ValueError('invalid timing sample')
        if not is_u64(row['score_ns']) or row['score_ns'] != sorted(times)[1]:
            raise ValueError('fitness is not the retained three-sample median')
        scores[row['query']] = row['score_ns']
        for sample in samples:
            answer = sample['answer']
            expected_key = ('normal_form' if row['query'] == 'normal_form' else
                            'interval' if row['query'].startswith('interval_') else 'sign')
            if set(answer) != {expected_key}:
                raise ValueError('answer does not match its declared query')
            if 'sign' in answer and answer['sign'] not in [None, expected_sign]:
                raise ValueError('certificate contradicts the independent sign')
            if answer.get('normal_form') is not None:
                exact = fraction(answer['normal_form'])
                lo, hi = intersect(lo, hi, exact, exact)
            if 'interval' in answer:
                a, b = map(fraction, answer['interval'])
                lo, hi = intersect(lo, hi, a, b)
            check_trace(sample)
    cache = response['cache_contract']
    for name in ['normal', 'affine', 'sign']:
        cold, warm = cache['cold'][name], cache['warm'][name]
        if cold is not None and warm != cold:
            raise ValueError('available cold fact was weakened or contradicted')
        if name == 'normal':
            if warm is not None and not lo <= fraction(warm) <= hi:
                raise ValueError('warm normal form contradicts the retained enclosures')
        elif warm not in [None, expected_sign]:
            raise ValueError('warm sign contradicts independent enclosure')
    fine = cache['refined_sign']
    if cache['cold']['sign'] is not None and fine != cache['cold']['sign']:
        raise ValueError('refinement discarded a known sign')
    if fine is not None and cache['warm']['sign'] != fine:
        raise ValueError('zero-refinement query discarded a prior finer proof')
    return scores


if __name__ == '__main__':
    import argparse
    import json
    from pathlib import Path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--response', type=Path, required=True)
    parser.add_argument('--inventory', type=Path, required=True)
    args = parser.parse_args()
    queries, _ = validate_inventory(json.loads(args.inventory.read_text()))
    scores = validate_response(json.loads(args.response.read_text()),
                               json.loads(args.input.read_text()), queries)
    print(json.dumps({'verified': True, 'query_scores': scores}))
