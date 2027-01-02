import unittest
from streaming import StreamReview,TTL
from timing import records
import incremental_review

from pathlib import Path

@unittest.skipUnless(Path("repeat/records.jsonl").is_file(), "Private streaming capture required")
class StreamTest(unittest.TestCase):
    cls_review=StreamReview
    @classmethod
    def setUpClass(cls):
        _,cam,aux=records('repeat')
        cls.cam=cam
        cls.aux=aux

    def test_rejected_aux_does_not_support_subsequent_agreement(self):
        for reason in ['wrong frame','review late','late models','camera absent',None]:
            review=self.cls_review()
            combined={}
            for i in range(264,709,2):
                if i in self.cam and not (i==700 and reason=='camera absent'):
                    review.accept(self.cam[i].copy())
                if i not in self.aux:continue
                event=self.aux[i].copy()
                if i==700 and reason=='wrong frame':event['decoded']+=1
                if i==700 and reason=='late models':event['returned']=event['stamp']+TTL+1
                review.accept(event,lambda:event['stamp']+TTL+(1 if i==700 and reason=='review late' else 0))
                combined[i]=event['review']
            self.assertEqual(combined[700].get('reason'),reason)
            self.assertTrue(any(r['rangeMatch'] for r in combined[696]['actors'].values()))
            for i in (704,708):
                self.assertEqual(any(r['rangeMatch'] for r in combined[i]['actors'].values()),not reason)
    def test_duplicate_and_wrong_phase(self):
        review=self.cls_review()
        event=self.aux[700].copy()
        review.accept(event)
        self.assertRaises(ValueError,review.accept,event)
        self.assertRaises(ValueError,review.accept,dict(event,i=702))
        review.accept(self.cam[700].copy())
        self.assertRaises(ValueError,review.accept,self.cam[700].copy())

class TestIncremental(StreamTest):
    cls_review=incremental_review.StreamReview

if __name__=='__main__':unittest.main()
